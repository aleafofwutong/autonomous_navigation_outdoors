cmake_minimum_required(VERSION 3.8)
project(m1_terrain_strategy_switcher)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(Threads REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/StrategyState.msg"
  DEPENDENCIES std_msgs
)

add_library(strategy_core
  src/robot_state_cache.cpp
  src/terrain_policy.cpp
  src/strategy_supervisor.cpp
  src/move_arbiter.cpp
)
target_include_directories(strategy_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(strategy_core PUBLIC Threads::Threads)

set(_vendor_default ON)
if(NOT CMAKE_SYSTEM_NAME STREQUAL "Linux" OR
   NOT CMAKE_SYSTEM_PROCESSOR MATCHES "^(aarch64|arm64)$")
  set(_vendor_default OFF)
endif()
option(M1_BUILD_VENDOR_NODE "Build the Orin/aarch64 Genisom SDK adapter and ROS node" ${_vendor_default})
set(GENISOM_ROBOT_SDK_ROOT
  "/home/nvidia/airbot_p6_teleop/third_party/genisom_robot_sdk"
  CACHE PATH "Absolute path to the pinned Genisom Robot SDK v0.2.2 on Orin")

if(M1_BUILD_VENDOR_NODE)
  find_package(m1_terrain_runtime_interfaces REQUIRED)
  if(NOT CMAKE_SYSTEM_NAME STREQUAL "Linux" OR
     NOT CMAKE_SYSTEM_PROCESSOR MATCHES "^(aarch64|arm64)$")
    message(FATAL_ERROR "M1_BUILD_VENDOR_NODE requires Orin/Linux aarch64; refusing to link the SDK on this host")
  endif()
  set(GENISOM_ROBOT_SDK_LIBRARY
    "${GENISOM_ROBOT_SDK_ROOT}/lib/aarch64/librobot_sdk.so.0.2.2")
  if(NOT EXISTS "${GENISOM_ROBOT_SDK_ROOT}/include/robot_sdk/sdk_client.hpp")
    message(FATAL_ERROR "Genisom SDK headers not found at ${GENISOM_ROBOT_SDK_ROOT}; v0.2.2 is required")
  endif()
  if(NOT EXISTS "${GENISOM_ROBOT_SDK_LIBRARY}")
    message(FATAL_ERROR "Pinned Genisom SDK v0.2.2 library not found: ${GENISOM_ROBOT_SDK_LIBRARY}")
  endif()

  add_library(genisom_sdk_adapter src/sdk_adapter.cpp)
  target_include_directories(genisom_sdk_adapter PRIVATE include)
  target_include_directories(genisom_sdk_adapter SYSTEM PRIVATE
    "${GENISOM_ROBOT_SDK_ROOT}/include")
  target_link_libraries(genisom_sdk_adapter PUBLIC strategy_core
    "${GENISOM_ROBOT_SDK_LIBRARY}")
  set_target_properties(genisom_sdk_adapter PROPERTIES
    BUILD_RPATH "${GENISOM_ROBOT_SDK_ROOT}/lib/aarch64"
    INSTALL_RPATH "${GENISOM_ROBOT_SDK_ROOT}/lib/aarch64")

  add_executable(strategy_node src/strategy_node.cpp)
  target_include_directories(strategy_node PRIVATE include)
  target_link_libraries(strategy_node strategy_core genisom_sdk_adapter)
  ament_target_dependencies(strategy_node
    diagnostic_msgs geometry_msgs m1_terrain_runtime_interfaces rclcpp std_msgs std_srvs)
  rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")
  target_link_libraries(strategy_node "${cpp_typesupport_target}")
  set_target_properties(strategy_node PROPERTIES
    BUILD_RPATH "${GENISOM_ROBOT_SDK_ROOT}/lib/aarch64"
    INSTALL_RPATH "${GENISOM_ROBOT_SDK_ROOT}/lib/aarch64")

  install(TARGETS genisom_sdk_adapter strategy_node
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib
    RUNTIME DESTINATION lib/${PROJECT_NAME})
  message(STATUS "M1 switcher vendor adapter: pinned ${GENISOM_ROBOT_SDK_LIBRARY}")
else()
  message(STATUS "M1 vendor node disabled; building portable core/tests only")
endif()

install(TARGETS strategy_core
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_strategy_supervisor test/test_strategy_supervisor.cpp)
  if(TARGET test_strategy_supervisor)
    target_include_directories(test_strategy_supervisor PRIVATE include test)
    target_link_libraries(test_strategy_supervisor strategy_core)
  endif()
endif()

ament_export_include_directories(include)
ament_export_libraries(strategy_core)
ament_package()
