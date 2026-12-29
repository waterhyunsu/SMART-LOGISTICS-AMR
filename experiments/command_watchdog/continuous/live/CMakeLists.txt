cmake_minimum_required(VERSION 3.16)
project(moveit_live_check LANGUAGES CXX)
find_package(ament_cmake REQUIRED)
foreach(dep rclcpp sensor_msgs nav_msgs geometry_msgs action_msgs)
  find_package(${dep} REQUIRED)
endforeach()
add_executable(live_check live_check.cpp)
target_compile_features(live_check PRIVATE cxx_std_17)
target_compile_options(live_check PRIVATE -Wall -Wextra -Werror)
ament_target_dependencies(live_check rclcpp sensor_msgs nav_msgs geometry_msgs action_msgs)

# Optional compile check against the separately staged guarded SDK.
if(MOVEIT_DRIVER_INCLUDE AND MOVEIT_DXL_INCLUDE)
  add_library(live_sdk_bridge OBJECT sdk_bridge.cpp)
  target_compile_features(live_sdk_bridge PRIVATE cxx_std_17)
  target_compile_options(live_sdk_bridge PRIVATE -Wall -Wextra -Werror)
  target_include_directories(live_sdk_bridge SYSTEM PRIVATE ${MOVEIT_DRIVER_INCLUDE} ${MOVEIT_DXL_INCLUDE})
  ament_target_dependencies(live_sdk_bridge rclcpp sensor_msgs nav_msgs geometry_msgs action_msgs)
endif()

if(MOVEIT_DRIVER_INCLUDE AND MOVEIT_DXL_INCLUDE AND MOVEIT_DXL_LIBRARY)
  add_executable(bench_node bench_node.cpp
    ${MOVEIT_DRIVER_INCLUDE}/../src/dynamixel_sdk_wrapper.cpp)
  target_compile_features(bench_node PRIVATE cxx_std_17)
  target_include_directories(bench_node SYSTEM PRIVATE ${MOVEIT_DRIVER_INCLUDE} ${MOVEIT_DXL_INCLUDE})
  ament_target_dependencies(bench_node rclcpp sensor_msgs nav_msgs geometry_msgs action_msgs)
  target_link_libraries(bench_node ${MOVEIT_DXL_LIBRARY})
endif()

if(TARGET bench_node)
  foreach(dep message_filters tf2 tf2_ros std_srvs)
    find_package(${dep} REQUIRED)
  endforeach()
  foreach(target nav_pty stationary_board)
    add_executable(${target} ${target}.cpp
      ${MOVEIT_DRIVER_INCLUDE}/../src/dynamixel_sdk_wrapper.cpp
      ${MOVEIT_DRIVER_INCLUDE}/../src/odometry.cpp)
    target_compile_features(${target} PRIVATE cxx_std_17)
    target_include_directories(${target} SYSTEM PRIVATE ${MOVEIT_DRIVER_INCLUDE} ${MOVEIT_DXL_INCLUDE})
    ament_target_dependencies(${target} rclcpp sensor_msgs nav_msgs geometry_msgs action_msgs
      message_filters tf2 tf2_ros std_srvs)
    target_link_libraries(${target} ${MOVEIT_DXL_LIBRARY})
  endforeach()
endif()
