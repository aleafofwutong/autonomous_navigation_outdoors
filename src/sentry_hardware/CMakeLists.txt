cmake_minimum_required(VERSION 3.8)
project(sentry_hardware)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# === 编译选项（传给 rs_driver） ===
add_definitions(-DPOINT_TYPE_XYZIRT)          # XYZIRT 点云格式
add_definitions(-DENABLE_DIFOP_PARSE)         # 解析 DIFOP 包
add_definitions(-DENABLE_IMU_DATA_PARSE)      # 解析 IMU 数据
# add_definitions(-DENABLE_EPOLL_RECEIVE)       # 禁用 epoll（有 EAGAIN 致命 bug），回退到 select 实现
add_definitions(-DENABLE_STAMP_WITH_LOCAL)    # 本地时间戳

# === ROS2 依赖 ===
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sentry_interfaces REQUIRED)

# === rs_driver（vendored，add_subdirectory，模仿 rslidar_sdk 做法） ===
# rs_driver v1.5.19 已作为普通源码直接提交到本仓库 rs_driver/ 目录（BSD-3-Clause，
# 上游 https://github.com/RoboSense-LiDAR/rs_driver.git）。克隆本仓库即可直接编译，
# 无需 git submodule 或手动 clone。
if(NOT EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/rs_driver/CMakeLists.txt")
  message(FATAL_ERROR
    "rs_driver not found at ${CMAKE_CURRENT_SOURCE_DIR}/rs_driver/.\n"
    "该目录应已随本仓库提交；若缺失，请检查工作区是否完整。")
endif()

add_subdirectory(rs_driver)
find_package(rs_driver REQUIRED)
include_directories(${rs_driver_INCLUDE_DIRS})

# === lidar_node（激光雷达驱动节点） ===
add_executable(lidar_node
  src/lidar_node.cpp
)

target_include_directories(lidar_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

target_link_libraries(lidar_node
  ${rs_driver_LIBRARIES}
)

ament_target_dependencies(lidar_node
  rclcpp
  sensor_msgs
  std_msgs
  sentry_interfaces
)

# === lidar_node（保留桩，未来扩展） ===
# add_executable(lidar_node src/lidar_node.cpp)
# ament_target_dependencies(lidar_node rclcpp sensor_msgs)

# === serial_node（保留桩，未来扩展） ===
# add_executable(serial_node src/serial_node.cpp)
# ament_target_dependencies(serial_node rclcpp std_msgs)

# === 安装 ===
install(TARGETS
  lidar_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  include/
  DESTINATION include
)

install(DIRECTORY
  launch
  config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
