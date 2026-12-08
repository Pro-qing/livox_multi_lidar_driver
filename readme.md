# Livox MID-360 与 MID-360S 多雷达驱动

本仓库按 ROS 版本组织驱动源码。`ros1_src/` 中的 ROS 1 驱动支持单独启动 MID-360 或 MID-360S，也支持同时启动两种型号。ROS 2 驱动计划提交到 `ros2_src/`。

使用 ROS 1 时，先编译 `livox_multi_lidar_driver` 并加载工作区环境。具体步骤见[包内编译说明](ros1_src/livox_multi_lidar_driver/README.md#编译)。

## 选择雷达并配置 YAML

部署时复制双雷达示例。示例中每个接收组各有一台雷达，在 `receivers` 中保留所需的组，再把示例 IP 换成现场地址。[双雷达 YAML 示例](ros1_src/livox_multi_lidar_driver/config/livox_multi_lidar.yaml)

| 启动场景 | 双雷达示例中要保留的接收组 |
| --- | --- |
| 仅启动 MID-360 | 只保留含 `model: mid360` 的组，示例 `host_ip` 为 `192.168.86.15` |
| 仅启动 MID-360S | 只保留含 `model: mid360s` 的组，示例 `host_ip` 为 `192.168.87.15` |
| 同时启动两种型号 | 保留两个接收组，每组填写对应的主机和雷达地址 |

每组的 `host_ip` 填本机接收雷达数据的网卡 IPv4 地址，`lidars` 列出向该地址发送数据的雷达。每台雷达单独配置以下字段。

- `model` 取 `mid360` 或 `mid360s`，`ip` 填该雷达的 IPv4 地址。
- `point_topic` 填以 `/` 开头的点云话题名，`frame_id` 填该雷达的点云坐标系。
- `publish_freq` 设置点云发布频率，默认 10 Hz。需要发布 IMU 数据时，填写以 `/` 开头的 `imu_topic`。

多台雷达共用一个接收 IP 时，把它们写在同一组的 `lidars` 列表中。四雷达示例有两个接收 IP，每个 IP 各接一台 MID-360 和一台 MID-360S。[四雷达 YAML 示例](ros1_src/livox_multi_lidar_driver/config/livox_multi_lidar_4lidar.yaml)

## 启动与检查

三个场景共用 `livox_multi_lidar.launch`。启动文件默认定位包内的双雷达 YAML，并通过 `config_file` 将配置文件的绝对路径传给驱动节点。[ROS 1 启动文件](ros1_src/livox_multi_lidar_driver/launch/livox_multi_lidar.launch)

使用包内双雷达示例时，可以用 `rospack find` 取得包的绝对路径。

```bash
roslaunch livox_multi_lidar_driver livox_multi_lidar.launch \
  config_file:="$(rospack find livox_multi_lidar_driver)/config/livox_multi_lidar.yaml"
```

使用现场配置时，将 `config_file` 指向实际 YAML 的绝对路径。例如，若配置文件保存在 `/etc/livox/lidars.yaml`，执行以下命令。

```bash
roslaunch livox_multi_lidar_driver livox_multi_lidar.launch \
  config_file:="/etc/livox/lidars.yaml"
```

按双雷达示例启动后，可在已加载 ROS 环境的终端按型号检查点云频率。双雷达同时运行时，可在两个终端分别执行。若修改过 `point_topic`，使用 YAML 中填写的话题名。

```bash
# MID-360
rostopic hz /points_16

# MID-360S
rostopic hz /points_mid
```
