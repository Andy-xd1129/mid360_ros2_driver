# mid360_ros2_driver

一个轻量级的 Livox MID-360 ROS2 驱动。

本项目基于 Livox 官方公开的通信协议，直接通过 UDP 接收并解析点云和 IMU 数据，旨在简化驱动部署流程，减少外部依赖，便于学习和二次开发。

**无需安装 [Livox SDK2](https://github.com/Livox-SDK/Livox-SDK2) 和官方驱动 [livox_ros_driver2](https://github.com/Livox-SDK/livox_ros_driver2)。**

![MID-360 Point Cloud](docs/images/mid360_rviz.png)

## 快速开始

已在 Ubuntu 22.04 和 ROS 2 Humble 上验证。

### 1. 配置网络

将本仓库克隆到 `~/mid360_ws/src/mid360_ros2_driver`，编辑 [config/mid360.yaml](config/mid360.yaml)。把 `host_ip` 改为电脑连接雷达的网卡 IP，把 `lidar_ip` 改为雷达 IP。

```yaml
mid360_node:
  ros__parameters:
    host_ip: "192.168.123.66"
    lidar_ip: "192.168.123.20"
    imu_port: 56401
    cloud_port: 56301
    publish_hz: 10.0
    imu_frame_id: "mid360_imu"
    cloud_frame_id: "mid360_link"
```

**启动前请确认雷达已向本机发送两路数据。** 按上面的示例，32 位直角坐标点云应发往 `192.168.123.66:56301`，IMU 应发往 `192.168.123.66:56401`。驱动只接收数据，修改 YAML 不会更改雷达端的发送目标。

### 2. 编译并启动

```bash
cd ~/mid360_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select mid360_ros2_driver --symlink-install
source install/setup.bash
ros2 launch mid360_ros2_driver mid360.launch.py
```

### 3. 查看数据

| 话题 | 消息类型 | 实测频率 |
| --- | --- | --- |
| `/livox/lidar` | `sensor_msgs/msg/PointCloud2` | 默认 10 Hz ，由 `publish_hz` 设置 |
| `/livox/imu` | `sensor_msgs/msg/Imu` | 约 200 Hz |

点云中的 `offset_time` 表示每个点相对帧起点的采样时间，单位为纳秒。

另开终端运行 `rviz2`，将 **Fixed Frame** 设为 `cloud_frame_id` 的值（默认 `mid360_link`），添加 **PointCloud2**，选择 `/livox/lidar`，将 **Reliability** 设为 **Best Effort**。

## References

- [Livox MID-360 Communication Protocol](https://livox-wiki-cn.readthedocs.io/zh-cn/latest/tutorials/new_product/mid360/livox_eth_protocol_mid360.html)

## 许可

[MIT License](LICENSE)
