cmake_minimum_required(VERSION 3.8)
project(mid360_ros2_driver)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)

add_executable(mid360_node
  src/mid360_node.cpp
  src/mid360_protocol.cpp
)

target_compile_features(mid360_node PRIVATE cxx_std_17)  
ament_target_dependencies(
  mid360_node
  "rclcpp"
  "sensor_msgs"
)

install(TARGETS mid360_node DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

ament_package()
