cmake_minimum_required(VERSION 3.16)
project(moveit_gid_capture LANGUAGES CXX)
find_package(rclcpp REQUIRED)
add_executable(gid_capture capture.cpp)
target_compile_features(gid_capture PRIVATE cxx_std_17)
target_link_libraries(gid_capture PRIVATE rclcpp::rclcpp)

add_executable(home_capture home_capture.cpp)
target_compile_features(home_capture PRIVATE cxx_std_17)
target_link_libraries(home_capture PRIVATE rclcpp::rclcpp)
# The trusted local owner rejects a group-writable reader even under umask 002.
add_custom_command(TARGET home_capture POST_BUILD
  COMMAND chmod 700 "$<TARGET_FILE:home_capture>" VERBATIM)
