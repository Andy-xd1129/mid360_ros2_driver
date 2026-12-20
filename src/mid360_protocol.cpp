#include "mid360_protocol.hpp"

#include <cstring>

// 从 MID‑360 的一个 UDP 包里，取出采样时间、三轴角速度和三轴加速度，写入 sample
// 给一段字节和它的长度，尝试解析；成功时把结果写进 sample，并返回 true
bool parse_imu(const std::uint8_t *data, std::size_t size, ImuSample &sample)
{
    // // 仅解析长度为 60 字节、协议版本为 0、数据类型为 0（IMU）的包
    if (size != 60 || data[0] != 0 || data[10] != 0) {
        return false;
    }

    static_assert(sizeof(float) == 4);
    // std::memcpy(目的地址, 来源地址, 字节数) 的方向是从第二个参数复制到第一个参数
    std::memcpy(&sample.sensor_ns, data + 28, sizeof(sample.sensor_ns));
    std::memcpy(sample.gyro,       data + 36, sizeof(sample.gyro));
    std::memcpy(sample.accel_g,    data + 48, sizeof(sample.accel_g));
    return true;
}


// 按雷达协议把实际收到的 1380 字节、96 个点的包读成有意义的数
bool parse_cloud(const std::uint8_t *data, std::size_t size, std::vector<Mid360Point> &packet_points)
{
  constexpr std::size_t header_size = 36;  // 包头占 36 字节，里面记录了数据类型、点数、时间等
  constexpr std::size_t point_size = 14;   // 32 位直角坐标格式，每个点占 14 字节

  // 清除上一个包的点。即使本次解析失败，调用方也不会读到旧点
  packet_points.clear();

  // 包头必须完整，协议版本为 0，数据类型为 1（32 位直角坐标）
  if (data == nullptr || size < header_size || data[0] != 0 || data[10] != 1) {
    return false;
  }

  // 从包头读取点数，确认实际包长恰好能装下这些点
  std::uint16_t point_count;
  std::memcpy(&point_count, data + 5, sizeof(point_count));
  if (point_count == 0 || size != header_size + point_size * point_count) {
    return false;
  }

  // 从包头读取首点时间和整包首末点的时间差
  // time_interval 是首末点的时间差，单位 0.1 μs。first_ns 是首点的雷达时间，单位 ns
  std::uint16_t time_interval;
  std::uint64_t first_ns;
  std::memcpy(&time_interval, data + 3, sizeof(time_interval));
  std::memcpy(&first_ns, data + 28, sizeof(first_ns));
  const std::uint64_t span_ns = static_cast<std::uint64_t>(time_interval) * 100;

  packet_points.resize(point_count);
  for (std::size_t i = 0; i < point_count; ++i) {
    // 跳过包头和前面 i 个点，找到当前点的第一个字节
    const auto *raw_point = data + header_size + i * point_size;// 当 i = 0，raw_point 指向 data[36]

    // 前 12 字节是三个有符号的 32 位整数，坐标单位从毫米转成米。
    std::int32_t xyz_mm[3];
    std::memcpy(xyz_mm, raw_point, sizeof(xyz_mm));

    auto &point = packet_points[i];
    point.x = xyz_mm[0] * 0.001f;
    point.y = xyz_mm[1] * 0.001f;
    point.z = xyz_mm[2] * 0.001f;
    point.reflectivity = raw_point[12];
    point.tag = raw_point[13];

    // 雷达把首点时间和整包首末点的时间差放在包头里。因此，Mid360Point 里的 sensor_ns 是驱动根据这些信息给每个点补上的
    // 按点序在首末时间之间均匀插值。只有一个点时，直接取首点时间
    point.sensor_ns = first_ns;
    if (point_count > 1) {
      point.sensor_ns += span_ns * i / (point_count - 1);
    }
  }

  return true;
}