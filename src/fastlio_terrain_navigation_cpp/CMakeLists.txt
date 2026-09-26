cmake_minimum_required(VERSION 3.8)
project(fastlio_terrain_navigation_cpp)

if(NOT CMAKE_CONFIGURATION_TYPES AND NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)

add_library(sensor_gateway_core
  src/sensor_gateway_core.cpp
)

add_library(terrain_perception_core
  src/terrain_perception_core.cpp
)
target_include_directories(terrain_perception_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(terrain_perception_core
  builtin_interfaces
  sensor_msgs
)
target_include_directories(sensor_gateway_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(sensor_gateway_core
  builtin_interfaces
  sensor_msgs
)

add_executable(sensor_gateway
  src/sensor_gateway_node.cpp
)
target_link_libraries(sensor_gateway sensor_gateway_core)
ament_target_dependencies(sensor_gateway
  rclcpp
  sensor_msgs
  std_msgs
)

add_executable(semantic_cloud_register
  src/semantic_cloud_register_node.cpp
)
target_link_libraries(
  semantic_cloud_register sensor_gateway_core terrain_perception_core)
ament_target_dependencies(semantic_cloud_register
  nav_msgs
  rclcpp
  sensor_msgs
  std_msgs
)

add_executable(ribbon_lidar_fusion
  src/ribbon_lidar_fusion_node.cpp
)
target_link_libraries(
  ribbon_lidar_fusion sensor_gateway_core terrain_perception_core)
ament_target_dependencies(ribbon_lidar_fusion
  rclcpp
  sensor_msgs
  std_msgs
)

add_executable(local_terrain_map
  src/local_terrain_map_node.cpp
)
target_link_libraries(local_terrain_map terrain_perception_core)
ament_target_dependencies(local_terrain_map
  nav_msgs
  rclcpp
  sensor_msgs
  std_msgs
)

install(TARGETS
  sensor_gateway_core
  terrain_perception_core
  sensor_gateway
  semantic_cloud_register
  ribbon_lidar_fusion
  local_terrain_map
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
install(FILES README.md DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_sensor_gateway_core
    test/test_sensor_gateway_core.cpp
  )
  if(TARGET test_sensor_gateway_core)
    target_link_libraries(test_sensor_gateway_core sensor_gateway_core)
    ament_target_dependencies(test_sensor_gateway_core
      builtin_interfaces
      sensor_msgs
    )
  endif()
  ament_add_gtest(test_terrain_perception_core
    test/test_terrain_perception_core.cpp
  )
  if(TARGET test_terrain_perception_core)
    target_link_libraries(test_terrain_perception_core terrain_perception_core)
    ament_target_dependencies(test_terrain_perception_core
      builtin_interfaces
      sensor_msgs
    )
  endif()
endif()

ament_export_include_directories(include)
ament_export_libraries(sensor_gateway_core terrain_perception_core)
ament_export_dependencies(builtin_interfaces nav_msgs sensor_msgs)
ament_package()
