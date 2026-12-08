#ifndef LIVOX_MULTI_LIDAR_DRIVER_NODES_HPP
#define LIVOX_MULTI_LIDAR_DRIVER_NODES_HPP

#include <atomic>
#include <string>

namespace ros {
class NodeHandle;
}

namespace livox_multi_lidar_driver {

/**
 * Supervise one receiver process per host IP. / 按接收 IP 管理驱动进程。
 * Subscribed Topics: none. / 无订阅话题。
 * Published Topics: none. / 工作进程发布传感器话题。
 * Parameters: ~config_file (string, required YAML path). / 必填的 YAML 路径。
 * TF Requirements: none. / 无 TF 依赖。
 * @return Zero on shutdown. / 正常退出返回零。
 */
int runSupervisor(const ros::NodeHandle& node, const std::atomic<bool>& stopping);

/**
 * Receive one host IP's MID-360 and MID-360S streams. / 接收一个 IP 对应的多台雷达。
 * Subscribed Topics: none. / SDK 提供以太网数据。
 * Published Topics: configured sensor_msgs/PointCloud2 and optional sensor_msgs/Imu.
 *                   / 发布配置指定的点云和可选 IMU 话题。
 * Parameters: receiver settings from the supervisor's SDK JSON. / 管理节点生成的接收组配置。
 * TF Requirements: headers carry configured frame IDs. No TF lookup or broadcast.
 *                  / 消息头使用配置坐标系，无 TF 查询或广播。
 * @return Zero on shutdown. / 正常退出返回零。
 */
int runReceiver(const ros::NodeHandle& node, const std::string& sdk_config_path,
                const std::atomic<bool>& stopping);

}  // namespace livox_multi_lidar_driver
#endif
