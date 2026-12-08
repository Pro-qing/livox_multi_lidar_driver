#include "packet.hpp"

#include <cmath>
#include <cstddef>
#include <cstring>
#include <limits>

namespace livox_multi_lidar_driver {
namespace {

static_assert(sizeof(CloudPoint) == 26, "Unexpected Livox PointCloud2 stride");
static_assert(__BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__, "Livox packets require little-endian decoding");
constexpr double kPi = 3.14159265358979323846;
constexpr std::size_t kMaxPacketSize = 8192;  // Limit used by SDK2 v1.3.1. / SDK 的接收缓冲上限。
constexpr std::uint64_t kNsPerSecond = 1000000000ULL;

/** Return the element size for a supported payload type, or zero. / 返回已支持的数据单元大小。 */
std::size_t pointSize(std::uint8_t type) {
  switch (type) {
    case kLivoxLidarImuData: return sizeof(LivoxLidarImuRawPoint);
    case kLivoxLidarCartesianCoordinateHighData: return sizeof(LivoxLidarCartesianHighRawPoint);
    case kLivoxLidarCartesianCoordinateLowData: return sizeof(LivoxLidarCartesianLowRawPoint);
    case kLivoxLidarSphericalCoordinateData: return sizeof(LivoxLidarSpherPoint);
    default: return 0;
  }
}

/** Read a packed SDK record into an aligned local value. / 将协议数据复制到本地结构体。 */
template <typename Raw>
Raw readSample(const Packet& packet, std::size_t index) {
  Raw sample;
  std::memcpy(&sample, packet.payload.data() + index * sizeof(Raw), sizeof(Raw));
  return sample;
}

/** Convert cartesian SDK coordinates to meters. / 将直角坐标转换为米。 */
template <typename Raw>
CloudPoint cartesian(const Raw& raw, double units_per_meter) {
  return {static_cast<float>(raw.x / units_per_meter), static_cast<float>(raw.y / units_per_meter),
          static_cast<float>(raw.z / units_per_meter), static_cast<float>(raw.reflectivity),
          raw.tag, 0, 0.0};
}

/** Convert a spherical SDK sample to cartesian coordinates. / 将球坐标转换为直角坐标。 */
CloudPoint spherical(const LivoxLidarSpherPoint& raw) {
  const double radius = raw.depth * 0.001;
  const double theta = raw.theta * (kPi / 18000.0);
  const double phi = raw.phi * (kPi / 18000.0);
  const double r_xy = radius * std::sin(theta);
  return {static_cast<float>(r_xy * std::cos(phi)), static_cast<float>(r_xy * std::sin(phi)),
          static_cast<float>(radius * std::cos(theta)), static_cast<float>(raw.reflectivity), raw.tag, 0, 0.0};
}

/** Append a packet's samples and assign line numbers and times. / 追加包内点并填充线号和时间戳。 */
template <typename Raw, typename Convert>
void appendSamples(const Packet& packet, std::vector<CloudPoint>& points, Convert convert) {
  const auto span_ns = static_cast<std::uint64_t>(packet.interval) * 100;
  // The interval spans the first and last samples. / 协议间隔为首点到尾点的总时长。
  const auto intervals = packet.count > 1 ? packet.count - 1 : 1;
  for (std::size_t i = 0; i < packet.count; ++i) {
    auto point = convert(readSample<Raw>(packet, i));
    point.timestamp = static_cast<double>(packet.timestamp + span_ns * i / intervals);
    point.line = i % 4;
    points.push_back(point);
  }
}

}  // namespace

bool copyPacket(const LivoxLidarEthernetPacket& source, Packet& packet) {
  const auto sample_size = pointSize(source.data_type);
  const std::uint16_t count = source.data_type == kLivoxLidarImuData ? 1 : source.dot_num;
  const auto payload_size = count * sample_size;
  if (payload_size == 0 || source.length > kMaxPacketSize ||
      source.length != offsetof(LivoxLidarEthernetPacket, data) + payload_size) {
    return false;
  }
  packet.received = SteadyClock::now();
  packet.clock_type = source.time_type;
  // Synchronized times are absolute. Free-running devices use host arrival time. / 同步包使用设备时间，无同步包使用主机到达时间。
  if (packet.clock_type == 1 || packet.clock_type == 2) {
    std::memcpy(&packet.timestamp, source.timestamp, sizeof(packet.timestamp));
  } else {
    packet.clock_type = 0;
    packet.timestamp = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::system_clock::now().time_since_epoch()).count();
  }
  constexpr auto kMaxStamp = std::numeric_limits<std::uint32_t>::max() * kNsPerSecond;
  if (packet.timestamp == 0 || packet.timestamp >= kMaxStamp) {
    return false;
  }
  packet.count = count;
  packet.interval = source.time_interval;
  packet.data_type = source.data_type;
  packet.payload.assign(source.data, source.data + payload_size);
  return true;
}

void appendPoints(const Packet& packet, std::vector<CloudPoint>& points) {
  if (packet.data_type == kLivoxLidarCartesianCoordinateHighData) {
    appendSamples<LivoxLidarCartesianHighRawPoint>(packet, points,
        [](const LivoxLidarCartesianHighRawPoint& sample) { return cartesian(sample, 1000.0); });
  } else if (packet.data_type == kLivoxLidarCartesianCoordinateLowData) {
    appendSamples<LivoxLidarCartesianLowRawPoint>(packet, points,
        [](const LivoxLidarCartesianLowRawPoint& sample) { return cartesian(sample, 100.0); });
  } else if (packet.data_type == kLivoxLidarSphericalCoordinateData) {
    appendSamples<LivoxLidarSpherPoint>(packet, points, spherical);
  }
}

bool decodeImu(const Packet& packet, LivoxLidarImuRawPoint& imu) {
  imu = readSample<LivoxLidarImuRawPoint>(packet, 0);
  return std::isfinite(imu.gyro_x) && std::isfinite(imu.gyro_y) && std::isfinite(imu.gyro_z) &&
         std::isfinite(imu.acc_x) && std::isfinite(imu.acc_y) && std::isfinite(imu.acc_z);
}

}  // namespace livox_multi_lidar_driver
