#ifndef LIVOX_MULTI_LIDAR_DRIVER_CONFIG_HPP
#define LIVOX_MULTI_LIDAR_DRIVER_CONFIG_HPP

#include <cstdint>
#include <map>
#include <string>
#include <vector>

namespace livox_multi_lidar_driver {

enum class Model { Mid360, Mid360s };

struct LidarConfig {
  Model model;
  std::string ip;
  std::uint32_t handle;
  std::string point_topic;
  std::string frame_id;
  double publish_freq;
  std::string imu_topic;
  std::string imu_frame_id;

  /** Compare effective device settings. / 比较两台设备的实际配置。 */
  bool operator==(const LidarConfig& other) const;
};

struct ReceiverConfig {
  std::string host_ip;
  std::vector<LidarConfig> lidars;

  /** Compare settings with devices sorted by IP. / 按排序后的设备 IP 比较接收组。 */
  bool operator==(const ReceiverConfig& other) const;
};

using DriverConfig = std::map<std::string, ReceiverConfig>;

/** Load and validate the public YAML at path. / 加载并验证指定路径的用户 YAML。 */
DriverConfig loadConfig(const std::string& path);

/** Read one receiver from the generated SDK JSON at path. / 从指定 SDK JSON 中读取一个接收组。 */
ReceiverConfig loadReceiverConfig(const std::string& path);

/** Return SDK JSON with the worker's device settings. / 生成包含工作进程设备配置的 SDK JSON。 */
std::string makeSdkConfig(const ReceiverConfig& receiver);

}  // namespace livox_multi_lidar_driver
#endif
