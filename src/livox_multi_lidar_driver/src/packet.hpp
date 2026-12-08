#ifndef LIVOX_MULTI_LIDAR_DRIVER_PACKET_HPP
#define LIVOX_MULTI_LIDAR_DRIVER_PACKET_HPP

#include <livox_lidar_def.h>

#include <chrono>
#include <cstdint>
#include <vector>

namespace livox_multi_lidar_driver {

using SteadyClock = std::chrono::steady_clock;

// Preserve SDK driver's PointXYZRTLT ROS layout. / 沿用 SDK 驱动的 PointXYZRTLT ROS 布局。
#pragma pack(push, 1)
struct CloudPoint {
  float x;
  float y;
  float z;
  float intensity;
  std::uint8_t tag;
  std::uint8_t line;
  double timestamp;
};
#pragma pack(pop)

struct Packet {
  SteadyClock::time_point received{};
  std::uint64_t timestamp = 0;
  std::uint16_t interval = 0;
  std::uint16_t count = 0;
  std::uint8_t data_type = 0;
  std::uint8_t clock_type = 0;
  std::vector<std::uint8_t> payload;
};

/** Copy a supported SDK packet to owned storage. Return false for an invalid packet. / 复制有效包到自有存储。 */
bool copyPacket(const LivoxLidarEthernetPacket& source, Packet& packet);

/** Append decoded points in meters to the frame. / 将以米为单位的点追加到当前帧。 */
void appendPoints(const Packet& packet, std::vector<CloudPoint>& points);

/** Decode one IMU sample. Return false for nonfinite values. / 解码一条有效的 IMU 数据。 */
bool decodeImu(const Packet& packet, LivoxLidarImuRawPoint& imu);

}  // namespace livox_multi_lidar_driver
#endif
