#include "config.hpp"
#include "nodes.hpp"
#include "packet.hpp"

#include <arpa/inet.h>
#include <livox_lidar_api.h>
#include <ros/ros.h>
#include <sensor_msgs/Imu.h>
#include <sensor_msgs/PointCloud2.h>
#include <sys/socket.h>
#include <unistd.h>

#include <atomic>
#include <cerrno>
#include <condition_variable>
#include <cstddef>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <system_error>
#include <thread>
#include <utility>

namespace livox_multi_lidar_driver {
namespace {

static_assert(LIVOX_LIDAR_SDK_MAJOR_VERSION > 1 ||
                  (LIVOX_LIDAR_SDK_MAJOR_VERSION == 1 &&
                   (LIVOX_LIDAR_SDK_MINOR_VERSION > 3 ||
                    (LIVOX_LIDAR_SDK_MINOR_VERSION == 3 && LIVOX_LIDAR_SDK_PATCH_VERSION >= 1))),
              "Livox-SDK2 v1.3.1 or later is required for MID-360S");
constexpr auto kStaleData = std::chrono::milliseconds(200);
constexpr std::size_t kPacketsPerLidar = 512;
constexpr std::size_t kMaxFramePoints = 1000000;
constexpr double kGravity = 9.80665;

/** Verify that this process can bind the configured receiver address. / 验证当前进程可以绑定配置的接收地址。 */
void checkHostAddress(const std::string& host_ip) {
  struct sockaddr_in address {};
  address.sin_family = AF_INET;
  inet_pton(AF_INET, host_ip.c_str(), &address.sin_addr);
  const int fd = socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC, 0);
  if (fd < 0) {
    throw std::system_error(errno, std::generic_category(), "create UDP socket");
  }
  const auto result = bind(fd, reinterpret_cast<const sockaddr*>(&address), sizeof(address));
  const int error = errno;
  close(fd);
  if (result != 0) {
    throw std::system_error(error, std::generic_category(), "receiver IP " + host_ip);
  }
}

/** Construct a PointCloud2 field from the corresponding packed sample member. / 根据点结构成员构造点云字段。 */
sensor_msgs::PointField field(const char* name, std::uint32_t offset, std::uint8_t type) {
  sensor_msgs::PointField result;
  result.name = name;
  result.offset = offset;
  result.datatype = type;
  result.count = 1;
  return result;
}

/** Log rejected SDK configuration commands. / 记录被 SDK 或设备拒绝的配置命令。 */
void onControlAck(livox_status status, std::uint32_t handle, LivoxLidarAsyncControlResponse* reply,
                  void* context) {
  if (status != kLivoxLidarStatusSuccess || !reply || reply->ret_code != 0) {
    ROS_WARN_STREAM("Livox " << static_cast<const char*>(context) << " failed for device handle "
                    << handle << ", SDK status " << status << ", device code "
                    << (reply ? static_cast<int>(reply->ret_code) : -1));
  }
}

/** Keep one LiDAR's queue and ROS publishers independent of other devices. / 每台雷达独立排队及发布。 */
class LidarStream {
 public:
  /** Initialize a stream with its validated model, timing and ROS settings. / 使用已验证的配置初始化单台雷达。 */
  explicit LidarStream(const LidarConfig& config)
      : config_(config), model_(config.model == Model::Mid360 ? kLivoxLidarTypeMid360 : kLivoxLidarTypeMid360s),
        period_(static_cast<std::int64_t>(1000000000.0 / config.publish_freq)) {}

  /** Stop processing and join before destroying queue state. / 销毁队列前停止并回收线程。 */
  ~LidarStream() {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      stopping_ = true;
    }
    ready_.notify_one();
    if (thread_.joinable()) {
      thread_.join();
    }
  }

  /** Advertise validated topic names and begin decoding queued packets. / 建立发布端并开始处理队列。 */
  void start(ros::NodeHandle& node) {
    points_pub_ = node.advertise<sensor_msgs::PointCloud2>(config_.point_topic, 2);
    if (!config_.imu_topic.empty()) {
      imu_pub_ = node.advertise<sensor_msgs::Imu>(config_.imu_topic, 16);
    }
    thread_ = std::thread(&LidarStream::process, this);
  }

  /** Record the model sent by the device during SDK discovery. / 记录设备发现时上报的实际型号。 */
  void discovered(std::uint8_t model) {
    detected_model_.store(model);
  }

  /** Enqueue a supported packet while its SDK buffer is still valid. / 在 SDK 缓冲仍有效时复制入队。 */
  void receive(std::uint8_t model, const LivoxLidarEthernetPacket& data) {
    if (model != model_ || modelMismatch() || (data.data_type == kLivoxLidarImuData && config_.imu_topic.empty())) {
      return;
    }
    Packet packet;
    if (!copyPacket(data, packet)) {
      return;
    }
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (queue_.size() >= kPacketsPerLidar) {
        queue_.pop_front();
      }
      queue_.push_back(std::move(packet));
    }
    ready_.notify_one();
  }

  /** Request sensor output when a configured device is discovered or goes quiet. / 设备发现或断流后请求恢复输出。 */
  void pollHardware() {
    const int detected = detected_model_.load();
    if (detected < 0) {
      return;
    }
    if (detected != model_) {
      if (!reported_model_) {
        ROS_ERROR_STREAM("Model mismatch for " << config_.ip << ": expected " << static_cast<int>(model_)
                         << ", detected " << detected);
        reported_model_ = true;
      }
      return;
    }
    if (!reported_model_) {
      ROS_INFO_STREAM("Connected to " << config_.ip << " (" << (config_.model == Model::Mid360 ? "MID-360" : "MID-360S")
                      << "), point topic " << config_.point_topic);
      reported_model_ = true;
    }
    const auto now = SteadyClock::now();
    if (now < next_command_) {
      return;
    }
    next_command_ = now + std::chrono::seconds(3);
    if (now - SteadyClock::time_point(SteadyClock::duration(last_cloud_.load())) > std::chrono::seconds(2)) {
      const auto status = SetLivoxLidarWorkMode(config_.handle, kLivoxLidarNormal, onControlAck, mode_command_);
      if (status != kLivoxLidarStatusSuccess) {
        onControlAck(status, config_.handle, nullptr, mode_command_);
      }
    }
    if (!config_.imu_topic.empty() &&
        now - SteadyClock::time_point(SteadyClock::duration(last_imu_.load())) > std::chrono::seconds(2)) {
      const auto status = EnableLivoxLidarImuData(config_.handle, onControlAck, imu_command_);
      if (status != kLivoxLidarStatusSuccess) {
        onControlAck(status, config_.handle, nullptr, imu_command_);
      }
    }
  }

 private:
  /** Check whether discovery confirmed an incompatible model. / 检查实机上报的型号与配置是否相符。 */
  bool modelMismatch() const {
    const int detected = detected_model_.load();
    return detected >= 0 && detected != model_;
  }

  /** Publish one point frame with the first packet's nanosecond timestamp. / 使用首包纳秒时间戳发布点云帧。 */
  void publishCloud(const std::vector<CloudPoint>& points, std::uint64_t stamp) {
    using sensor_msgs::PointField;
    sensor_msgs::PointCloud2 message;
    message.header.stamp.fromNSec(stamp);
    message.header.frame_id = config_.frame_id;
    message.height = 1;
    message.width = points.size();
    message.is_bigendian = false;
    message.is_dense = true;
    message.fields = {
        field("x", offsetof(CloudPoint, x), PointField::FLOAT32),
        field("y", offsetof(CloudPoint, y), PointField::FLOAT32),
        field("z", offsetof(CloudPoint, z), PointField::FLOAT32),
        field("intensity", offsetof(CloudPoint, intensity), PointField::FLOAT32),
        field("tag", offsetof(CloudPoint, tag), PointField::UINT8),
        field("line", offsetof(CloudPoint, line), PointField::UINT8),
        field("timestamp", offsetof(CloudPoint, timestamp), PointField::FLOAT64)};
    message.point_step = sizeof(CloudPoint);
    message.row_step = message.width * message.point_step;
    message.data.resize(message.row_step);
    std::memcpy(message.data.data(), points.data(), message.row_step);
    points_pub_.publish(message);
  }

  /** Publish gyro readings and convert accelerometer g values to m/s². / 发布角速度并将加速度换算为米每二次方秒。 */
  void publishImu(const Packet& packet) {
    LivoxLidarImuRawPoint sample;
    if (!decodeImu(packet, sample)) {
      return;
    }
    sensor_msgs::Imu message;
    message.header.stamp.fromNSec(packet.timestamp);
    message.header.frame_id = config_.imu_frame_id;
    message.orientation_covariance[0] = -1.0;  // The device reports no orientation. / 设备不提供姿态。
    message.angular_velocity.x = sample.gyro_x;
    message.angular_velocity.y = sample.gyro_y;
    message.angular_velocity.z = sample.gyro_z;
    message.linear_acceleration.x = sample.acc_x * kGravity;
    message.linear_acceleration.y = sample.acc_y * kGravity;
    message.linear_acceleration.z = sample.acc_z * kGravity;
    imu_pub_.publish(message);
    last_imu_.store(packet.received.time_since_epoch().count());
  }

  /** Decode without holding the SDK callback mutex and flush at the configured frequency. / 在锁外解码并按配置频率发布。 */
  void process() {
    std::vector<CloudPoint> points;
    std::deque<Packet> pending;
    auto deadline = SteadyClock::now() + period_;
    SteadyClock::time_point last_receive{};
    std::uint64_t frame_stamp = 0;
    std::uint64_t last_stamp = 0;
    std::uint8_t frame_clock = 0;
    while (ros::ok()) {
      {
        std::unique_lock<std::mutex> lock(mutex_);
        ready_.wait_until(lock, deadline, [this] { return stopping_ || !queue_.empty(); });
        if (stopping_) {
          return;
        }
        pending.swap(queue_);
      }
      for (const auto& packet : pending) {
        if (modelMismatch() || SteadyClock::now() - packet.received > kStaleData) {
          continue;
        }
        if (packet.data_type == kLivoxLidarImuData) {
          publishImu(packet);
          continue;
        }
        // A disconnect or clock change ends the previous frame. / 设备断流或时钟变化时丢弃旧帧。
        if (packet.received - last_receive > kStaleData || packet.clock_type != frame_clock ||
            packet.timestamp < last_stamp || points.size() + packet.count > kMaxFramePoints) {
          points.clear();
        }
        if (points.empty()) {
          frame_stamp = packet.timestamp;
          frame_clock = packet.clock_type;
        }
        appendPoints(packet, points);
        last_stamp = packet.timestamp;
        last_receive = packet.received;
        last_cloud_.store(last_receive.time_since_epoch().count());
      }
      pending.clear();
      const auto now = SteadyClock::now();
      if (now >= deadline) {
        if (!points.empty() && !modelMismatch() && now - last_receive <= kStaleData) {
          publishCloud(points, frame_stamp);
        }
        points.clear();
        deadline += period_;
        if (deadline <= now) {
          deadline = now + period_;
        }
      }
    }
  }

  const LidarConfig config_;
  const std::uint8_t model_;
  const std::chrono::nanoseconds period_;
  std::atomic<int> detected_model_{-1};
  std::atomic<SteadyClock::rep> last_cloud_{0};
  std::atomic<SteadyClock::rep> last_imu_{0};
  bool reported_model_ = false;
  SteadyClock::time_point next_command_{};
  char mode_command_[sizeof("normal work mode")] = "normal work mode";
  char imu_command_[sizeof("enable IMU")] = "enable IMU";
  std::mutex mutex_;
  std::condition_variable ready_;
  std::deque<Packet> queue_;
  bool stopping_ = false;
  ros::Publisher points_pub_;
  ros::Publisher imu_pub_;
  std::thread thread_;
};

/** Own the SDK lifetime and route packets by source IPv4 handle. / 管理 SDK 生命周期并按来源 IPv4 路由数据。 */
class SdkReceiver {
 public:
  /** Prepare an immutable handle table before registering SDK callbacks. / 注册回调前构建只读设备索引。 */
  explicit SdkReceiver(const ReceiverConfig& receiver) {
    for (const auto& lidar : receiver.lidars) {
      streams_.emplace(lidar.handle, std::make_shared<LidarStream>(lidar));
    }
  }

  /** Stop SDK callbacks before releasing their per-device contexts. / 先停止 SDK 回调，再释放设备上下文。 */
  ~SdkReceiver() {
    if (initialized_) {
      LivoxLidarSdkUninit();
    }
  }

  /** Initialize Livox SDK and start device publishing. / 初始化 SDK 并启动设备发布线程。 */
  void start(ros::NodeHandle& node, const std::string& path) {
    LivoxLidarSdkVer version{};
    GetLivoxLidarSdkVer(&version);
    if (version.major != LIVOX_LIDAR_SDK_MAJOR_VERSION || version.minor != LIVOX_LIDAR_SDK_MINOR_VERSION ||
        version.patch != LIVOX_LIDAR_SDK_PATCH_VERSION) {
      throw std::runtime_error("Livox-SDK2 headers and linked library have different versions");
    }
    SetLivoxLidarPointCloudCallBack(onData, this);
    SetLivoxLidarImuDataCallback(onData, this);
    SetLivoxLidarInfoChangeCallback(onInfo, this);
    if (!LivoxLidarSdkInit(path.c_str())) {
      ROS_FATAL("Livox SDK initialization failed");
      // SDK2 can leave I/O threads on partial initialization. / SDK 初始化失败时可能已有 I/O 线程。
      std::_Exit(EXIT_FAILURE);
    }
    initialized_ = true;
    for (const auto& stream : streams_) {
      stream.second->start(node);
    }
  }

  /** Poll device command state outside the SDK threads. / 在 SDK 回调线程之外处理控制状态。 */
  void poll() const {
    for (const auto& stream : streams_) {
      stream.second->pollHardware();
    }
  }

 private:
  /** Dispatch a data packet only for a configured device handle. / 仅处理已配置设备的包。 */
  static void onData(std::uint32_t handle, std::uint8_t model, LivoxLidarEthernetPacket* data, void* context) {
    const auto& streams = static_cast<const SdkReceiver*>(context)->streams_;
    const auto stream = streams.find(handle);
    if (data && stream != streams.end()) {
      stream->second->receive(model, *data);
    }
  }

  /** Dispatch the SDK's discovered model for a configured device. / 分发已配置设备的型号信息。 */
  static void onInfo(std::uint32_t handle, const LivoxLidarInfo* info, void* context) {
    const auto& streams = static_cast<const SdkReceiver*>(context)->streams_;
    const auto stream = streams.find(handle);
    if (info && stream != streams.end()) {
      stream->second->discovered(info->dev_type);
    }
  }

  std::map<std::uint32_t, std::shared_ptr<LidarStream>> streams_;
  bool initialized_ = false;
};

}  // namespace

int runReceiver(const ros::NodeHandle& private_node, const std::string& sdk_config_path,
                const std::atomic<bool>& stopping) {
  const auto config = loadReceiverConfig(sdk_config_path);
  checkHostAddress(config.host_ip);
  ros::NodeHandle node(private_node, "/");
  SdkReceiver receiver(config);
  receiver.start(node, sdk_config_path);
  ROS_INFO_STREAM("Livox receiver ready on " << config.host_ip);
  while (!stopping.load() && ros::ok()) {
    receiver.poll();
    std::this_thread::sleep_for(std::chrono::milliseconds(150));
  }
  return 0;
}

}  // namespace livox_multi_lidar_driver
