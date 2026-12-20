#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

struct ImuSample {
  std::uint64_t sensor_ns; // 雷达采样时间戳，8 字节，单位 ns
  float gyro[3];    // rad/s
  float accel_g[3]; // g
};

struct Mid360Point {
  float x, y, z;               // 点在雷达坐标系中的位置，单位 m
  std::uint8_t reflectivity;   // 反射率
  std::uint8_t tag;            // 点标签
  std::uint64_t sensor_ns;     // 这个点的采样时间，雷达时钟，单位 ns
};


// 解析一个 IMU 包，成功时将测量值写入 sample，并返回 true
bool parse_imu(const std::uint8_t *data, std::size_t size, ImuSample &sample);

// 解析一个点云包，成功时将本包的点写入 packet_points，并返回 true
bool parse_cloud(const std::uint8_t *data, std::size_t size, std::vector<Mid360Point> &packet_points);