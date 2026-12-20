#include <cerrno>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <arpa/inet.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>

#include "mid360_protocol.hpp"


// 将一帧点云打包为 ROS 2 PointCloud2 消息
// points：当前帧的所有点，XYZ 单位为米，sensor_ns 为每个点的雷达采样时间
// frame_start_ns：当前帧在雷达时钟上的起始时间，单位 ns
// sensor_to_ros_offset_ns：ROS 时间减去雷达时间的偏移量，与 IMU 共用，单位 ns
sensor_msgs::msg::PointCloud2 make_cloud_msg(const std::vector<Mid360Point> &points, std::uint64_t frame_start_ns, std::int64_t sensor_to_ros_offset_ns, const std::string &cloud_frame_id)
{
  using PointField = sensor_msgs::msg::PointField;//为类型取了个短名，后面写 PointField 就等于写 sensor_msgs::msg::PointField

  sensor_msgs::msg::PointCloud2 msg;

  // 整帧时间戳：帧起点的雷达时间，加上和 IMU 共用的时钟偏移
  const auto ros_start_ns = static_cast<std::int64_t>(frame_start_ns) + sensor_to_ros_offset_ns;
  msg.header.stamp = rclcpp::Time(ros_start_ns);
  msg.header.frame_id = cloud_frame_id; // 告诉 RViz：这些点的 XYZ 是在 mid360_link 坐标系下表达的

  // 点按一行连续存储。例如一帧 20000 个点，则 height = 1，width = 20000
  msg.height = 1;
  msg.width = static_cast<std::uint32_t>(points.size());
  msg.is_bigendian = false;  // data 中的多字节数值使用小端字节序
  msg.is_dense = false;
  msg.point_step = 24;    // 每个点占 24 字节，包含末尾的 3 个填充字节
  msg.row_step = msg.width * msg.point_step; // 一行占用的字节数
  // 添加一个字段的读取规则。整帧所有点共用同一份规则
  auto add_field = [&](const char *name, std::uint32_t offset, std::uint8_t type) {
    PointField field;
    field.name = name;
    field.offset = offset;
    field.datatype = type;
    field.count = 1;
    msg.fields.push_back(field);
  };
  // 定义单个点的 24 字节布局。下面写入 data 时使用相同的偏移和类型
  add_field("x",            0, PointField::FLOAT32);
  add_field("y",            4, PointField::FLOAT32);
  add_field("z",            8, PointField::FLOAT32);
  add_field("intensity",   12, PointField::FLOAT32);
  add_field("offset_time", 16, PointField::UINT32);
  add_field("tag",         20, PointField::UINT8);
  // 字节 21～23 留作填充，使下一个点仍从 4 字节边界开始

  msg.data.resize(msg.row_step); // 为整帧分配可写空间

  for (std::size_t i = 0; i < points.size(); ++i) {
    const auto &point = points[i];// 引用第 i 个输入点，避免复制
    auto *dst = msg.data.data() + i * msg.point_step;// 第 i 个点在输出数组中的起始地址
    // 雷达反射率是 uint8_t，输出字段 intensity 定义为 float
    const float intensity = static_cast<float>(point.reflectivity);
    const auto offset_ns = static_cast<std::uint32_t>(point.sensor_ns - frame_start_ns);

    std::memcpy(dst + 0,  &point.x,   sizeof(point.x));
    std::memcpy(dst + 4,  &point.y,   sizeof(point.y));
    std::memcpy(dst + 8,  &point.z,   sizeof(point.z));
    std::memcpy(dst + 12, &intensity, sizeof(intensity));
    std::memcpy(dst + 16, &offset_ns, sizeof(offset_ns));
    dst[20] = point.tag;
  }

  return msg;
}

// 创建并绑定一个用于接收 UDP 数据的 socket
static int open_udp_receiver(const in_addr &host_addr, std::uint16_t port, const rclcpp::Logger &logger)
{
  sockaddr_in local{};
  local.sin_family = AF_INET;
  local.sin_addr = host_addr;
  local.sin_port = htons(port);

  const int fd = socket(AF_INET, SOCK_DGRAM, 0);
  if (fd < 0) {
    RCLCPP_ERROR(logger, "创建 UDP socket 失败，端口 %u: %s", static_cast<unsigned>(port), std::strerror(errno));
    return -1;
  }

  if (bind(fd, reinterpret_cast<const sockaddr *>(&local), sizeof(local)) < 0) {
    RCLCPP_ERROR(logger, "绑定本机 UDP 端口 %u 失败: %s", static_cast<unsigned>(port), std::strerror(errno));
    close(fd);
    return -1;
  }

  return fd;
}

bool run_driver(const rclcpp::Node::SharedPtr &node)
{
  const auto logger = node->get_logger();

  // 1. 读取网络配置
  const auto host_ip = node->declare_parameter<std::string>("host_ip", "");
  const auto lidar_ip = node->declare_parameter<std::string>("lidar_ip", "");
  const auto imu_port = node->declare_parameter<std::int64_t>("imu_port", 56401);
  const auto cloud_port = node->declare_parameter<std::int64_t>("cloud_port", 56301);

  // 2. 读取点云发布频率
  const auto publish_hz = node->declare_parameter<double>("publish_hz", 10.0);

  // 3. 读取坐标系名称
  const auto imu_frame_id = node->declare_parameter<std::string>("imu_frame_id", "mid360_imu");
  const auto cloud_frame_id = node->declare_parameter<std::string>("cloud_frame_id", "mid360_link");

  // 检查端口范围，两个接收端口不能相同
  if (imu_port < 1 || imu_port > 65535 || cloud_port < 1 || cloud_port > 65535 || imu_port == cloud_port) {
    RCLCPP_ERROR(logger, "无效的 UDP 端口配置");
    return false;
  }

  // 检查点云发布频率
  if (!std::isfinite(publish_hz) || publish_hz <= 0.0) {
    RCLCPP_ERROR(logger, "无效的 publish_hz: %.3f", publish_hz);
    return false;
  }

  // 确保帧内时间偏移能够使用 uint32_t 纳秒表示
  const double duration_ns = 1e9 / publish_hz;
  if (duration_ns < 1.0 || duration_ns > std::numeric_limits<std::uint32_t>::max()) {
    RCLCPP_ERROR(logger, "点云组帧时间超出支持范围");
    return false;
  }

  const auto frame_duration_ns = static_cast<std::uint64_t>(std::llround(duration_ns));

  auto imu_pub = node->create_publisher<sensor_msgs::msg::Imu>("/livox/imu", rclcpp::SensorDataQoS());
  auto cloud_pub = node->create_publisher<sensor_msgs::msg::PointCloud2>("/livox/lidar", rclcpp::SensorDataQoS());

  // 1. 解析配置中的两个 IPv4 地址：本机地址用于绑定，雷达地址用于核对发送方
  in_addr host_addr{};
  if (inet_pton(AF_INET, host_ip.c_str(), &host_addr) != 1) {
    RCLCPP_ERROR(logger, "无效的 host_ip: %s", host_ip.c_str());
    return false;
  }
  in_addr expected_lidar{};
  if (inet_pton(AF_INET, lidar_ip.c_str(), &expected_lidar) != 1) {
    RCLCPP_ERROR(logger, "无效的 lidar_ip: %s", lidar_ip.c_str());
    return false;
  }

  // 2. 在同一个本机 IP 上，分别打开 IMU 和点云接收端口
  const int imu_fd = open_udp_receiver(host_addr, static_cast<std::uint16_t>(imu_port), logger);
  if (imu_fd < 0) return false;

  const int cloud_fd = open_udp_receiver(host_addr, static_cast<std::uint16_t>(cloud_port), logger);
  if (cloud_fd < 0) {
    close(imu_fd);
    return false;
  }
  RCLCPP_INFO(logger, "MID-360 ready: host=%s, lidar=%s, cloud=%.1f Hz", host_ip.c_str(), lidar_ip.c_str(), publish_hz);

  std::uint8_t imu_buffer[2048];
  std::uint8_t cloud_buffer[2048];
  std::optional<std::int64_t> sensor_to_ros_offset_ns;  // 首个有效 IMU 包到达后赋值

  pollfd sockets[2] = {
    {imu_fd, POLLIN, 0},    // IMU
    {cloud_fd, POLLIN, 0}   // 点云
  };
  // 点云组帧
  std::vector<Mid360Point> packet_points;  // 当前 UDP 包的点
  std::vector<Mid360Point> frame_points;   // 当前帧的点
  frame_points.reserve(20000);
  std::optional<std::uint64_t> frame_start_ns;  // 当前帧起始时间

  bool success = true;// 正常退出时返回 true，poll 或 recvfrom 发生致命错误时置为 false
  while (rclcpp::ok()) {
    const int ready = poll(sockets, 2, 1000);  // 最长等 1000 ms
    if (ready < 0) {
      if (errno == EINTR) continue;
      RCLCPP_ERROR(logger, "poll 失败: %s", std::strerror(errno));
      success = false;
      break;
    } 
    if (ready == 0) continue;
    // 点云端口可读，接收一个 UDP 包并记录发送方。
    if (sockets[1].revents & POLLIN) {
      sockaddr_in sender{};
      socklen_t sender_size = sizeof(sender);
      const auto cloud_bytes = recvfrom(cloud_fd, cloud_buffer, sizeof(cloud_buffer), MSG_DONTWAIT, reinterpret_cast<sockaddr *>(&sender), &sender_size);

      if (cloud_bytes < 0) {
        const int err = errno;
        if (err != EINTR && err != EAGAIN && err != EWOULDBLOCK) {
          RCLCPP_ERROR(logger, "接收点云失败: %s", std::strerror(err));
          success = false;
          break;
        }
      } else if (sender.sin_addr.s_addr == expected_lidar.s_addr && parse_cloud(cloud_buffer, static_cast<std::size_t>(cloud_bytes), packet_points)) {
        // 根据每个点的采样时间进行组帧
        for (const auto &point : packet_points) { 
          // 第一个点确定组帧起点，早于当前窗口的迟到点直接跳过
          if (!frame_start_ns.has_value()) frame_start_ns = point.sensor_ns;
          if (point.sensor_ns < *frame_start_ns) continue;

          const auto elapsed_ns = point.sensor_ns - *frame_start_ns;
          if (elapsed_ns >= frame_duration_ns) {
            // 发布上一帧
            if (sensor_to_ros_offset_ns.has_value() && !frame_points.empty()) { // 达到或超过 100 ms 时，先处理上一帧：如果已经有雷达时钟到 ROS 时钟的偏移，而且帧里有点，就发布；随后清空容器、更新窗口起点
              cloud_pub->publish(make_cloud_msg(frame_points, *frame_start_ns, *sensor_to_ros_offset_ns, cloud_frame_id));
            }
            // 清空上一帧，推进到当前点所属的时间窗口
            frame_points.clear();
            *frame_start_ns += (elapsed_ns / frame_duration_ns) * frame_duration_ns;
          }
          frame_points.push_back(point);
        }
      }
    }
    
    // 这一轮 IMU 也可读，就继续执行下面原有的 IMU 接收和发布代码。
    if (!(sockets[0].revents & POLLIN)) continue;
    // 1. 收包：将 IMU 数据读入 imu_buffer，并核对发送方 IP
    sockaddr_in sender{};
    socklen_t sender_size = sizeof(sender);

    const auto imu_bytes = recvfrom(imu_fd, imu_buffer, sizeof(imu_buffer), MSG_DONTWAIT, reinterpret_cast<sockaddr *>(&sender), &sender_size);
    if (imu_bytes < 0) {
      const int err = errno; // 保存本次 recvfrom 的错误码
      if (err == EINTR || err == EAGAIN || err == EWOULDBLOCK) continue;// 被信号打断或暂时无数据，进入下一轮
      RCLCPP_ERROR(logger, "接收 IMU 失败: %s", std::strerror(err));
      success = false;
      break;
    }
    if (sender.sin_addr.s_addr != expected_lidar.s_addr) continue;// 只处理来自配置中 lidar_ip 的数据包

    // 2. 解析：从实际收到的字节中取出时间戳、三轴角速度和三轴加速度
    ImuSample sample{};
    if (!parse_imu(imu_buffer, static_cast<std::size_t>(imu_bytes), sample)) continue;

    // 3. 发布：首包建立时钟偏移，后续测量共用该偏移
    const auto sensor_ns = static_cast<std::int64_t>(sample.sensor_ns);
    if (!sensor_to_ros_offset_ns.has_value()) {
      sensor_to_ros_offset_ns = node->now().nanoseconds() - sensor_ns;
    }

    sensor_msgs::msg::Imu msg;
    msg.header.stamp = rclcpp::Time(sensor_ns + *sensor_to_ros_offset_ns);
    msg.header.frame_id = imu_frame_id;
    msg.orientation_covariance[0] = -1.0; // 本消息未提供姿态估计
    // 把陀螺仪三个轴依次写进 ROS 消息，单位为 rad/s
    msg.angular_velocity.x = sample.gyro[0];
    msg.angular_velocity.y = sample.gyro[1];
    msg.angular_velocity.z = sample.gyro[2];
    // 雷达包中的加速度以 g 为单位，ROS 消息用 m/s²
    constexpr double g_to_mps2 = 9.80665;
    msg.linear_acceleration.x = sample.accel_g[0] * g_to_mps2;
    msg.linear_acceleration.y = sample.accel_g[1] * g_to_mps2;
    msg.linear_acceleration.z = sample.accel_g[2] * g_to_mps2;

    imu_pub->publish(msg);
  }  
  close(cloud_fd);
  close(imu_fd);
  return success;
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("mid360_node");

  const bool success = run_driver(node);

  rclcpp::shutdown();
  return success ? 0 : 1;
}
