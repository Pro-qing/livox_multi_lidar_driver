# Livox 多接收 IP 雷达驱动

`livox_multi_lidar_driver` 在 ROS 1 中通过一条启动命令接入多台 MID-360 和 MID-360S。每个主机接收 IP 由一个进程负责，每组可以混接两种型号。每台雷达独立发布 `sensor_msgs/PointCloud2` 和配置启用的 `sensor_msgs/Imu`。

## 编译

使用 Linux、ROS 1 Melodic、Catkin、CMake 和 C++14。ROS 依赖包括 `roscpp`、`sensor_msgs` 和 `roslaunch`。Livox-SDK2 `v1.3.1`、yaml-cpp `0.8.0` 和 JsonCpp `1.9.6` 从包内源码编译并静态链接，支持离线构建。原先的 `LIVOX_SDK2_ROOT` 设置可以移除。 [内置依赖与版本](third_party/README.md)

```bash
docker start ant_ros1_v2
docker exec -u autoware --workdir=/home/autoware/work/autoware.ai ant_ros1_v2 /bin/bash -lc \
  'source /opt/ros/melodic/setup.bash && source install/setup.bash && ./make.sh livox_multi_lidar_driver'
```

移植时将整个 `livox_multi_lidar_driver` 源码目录复制到新 ROS 1 工作区的 `src/`。在新工作区根目录执行以下命令。

```bash
source /opt/ros/melodic/setup.bash
colcon build --packages-select livox_multi_lidar_driver --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

## 配置与启动

包内的 `launch/livox_multi_lidar.launch` 默认读取两雷达示例 `config/livox_multi_lidar.yaml`。四雷达示例 `config/livox_multi_lidar_4lidar.yaml` 使用两个接收 IP，每个 IP 各接一台 MID-360 和一台 MID-360S。部署时复制所需示例，填入实际雷达地址和当前主机可绑定的接收 IP。

在当前工程根目录加载 ROS 和工作区环境。

```bash
source /opt/ros/melodic/setup.bash
source autoware.ai/install/setup.bash
```

通过 `config_file` 选择四雷达示例。实际运行时传入填写好地址的 YAML 绝对路径。

```bash
roslaunch livox_multi_lidar_driver livox_multi_lidar.launch \
  config_file:="$(rospack find livox_multi_lidar_driver)/config/livox_multi_lidar_4lidar.yaml"
```

每个 `receivers` 项配置一个 `host_ip` 和 `lidars` 列表。`receivers: []` 停止所有接收组，管理节点继续监控配置文件。

| YAML 字段 | 取值 |
| --- | --- |
| `host_ip` | 主机接收 IPv4 |
| `model` | `mid360` 或 `mid360s` |
| `ip` | 雷达 IPv4 |
| `point_topic` | 绝对 ROS 点云话题名 |
| `frame_id` | 点云坐标系 |
| `publish_freq` | 点云频率，范围 0.5–100 Hz，默认 10 Hz |
| `imu_topic` | 可选的绝对 ROS IMU 话题名，省略时关闭 IMU 发布 |
| `imu_frame_id` | 可选的 IMU 坐标系，默认采用 `frame_id` |

接收 IP、雷达 IP 和输出话题名在整份配置中分别保持唯一。SDK 使用设备端 UDP 端口 `56100`、`56200`、`56300`、`56400`、`56500`，接收端相应使用 `56101` 至 `56501` 的五个对应端口。SDK 发现使用 UDP `56000`。每组的设备 IP 清单独立，且可以在同一个接收 IP 的 `lidars` 中混填多台 MID-360 和 MID-360S。

## 运行与诊断

- 管理节点加载完整配置后启动各组。工作进程向 SDK 注册设备 IP 和型号，按设备分配有界队列及发布线程。设备发现、工作模式和 IMU 启用状态由工作进程日志报告。
- 修改或原子替换 YAML 后，管理节点会验证整份文件并更新受影响的接收组。无效配置保留上次有效配置。工作进程退出后约 3 秒重试该组，退出管理节点时会回收所有子进程。
- 点云保留 `x`、`y`、`z`、`intensity`、`tag`、`line` 和 `timestamp` 字段。坐标单位为米，`timestamp` 是每点绝对纳秒时间，`header.stamp` 是首包首点时间。PTP 或 GPS 同步数据使用雷达时间，其余数据使用主机收包时间。设备断流时跳过空帧，丢弃超时数据。IMU 角速度为 rad/s，加速度为 m/s²。
- 用 `rosnode list` 检查管理节点及下面的 `receiver_*` 节点，用 `rostopic hz /points_mid` 检查频率，用 `rostopic echo -n 1 /points_mid/header` 检查时间戳和坐标系。各输出沿用自己的坐标系，TF 由部署侧提供。设备地址、接收 IP、发现广播路由和实际时钟源由部署网络决定。
