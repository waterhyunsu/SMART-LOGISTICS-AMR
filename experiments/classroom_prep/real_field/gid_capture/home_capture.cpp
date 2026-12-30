// One static map and five fresh AMCL takes. No hardware, goals or publishers.
#include <cstdlib>
#include <iostream>
#include <stdexcept>
#include <string>
#include <sys/stat.h>
#include <unistd.h>
#include <rclcpp/rclcpp.hpp>

namespace
{
void emit(char tag, const rclcpp::SerializedMessage & data, const rclcpp::MessageInfo & info)
{
  const auto & sample = info.get_rmw_message_info();
  const auto & cdr = data.get_rcl_serialized_message();
  static_assert(RMW_GID_STORAGE_SIZE == 16);
  if (sample.from_intra_process || !cdr.buffer_length || cdr.buffer_length > UINT32_MAX) {
    throw std::runtime_error("invalid HOME sample");
  }
  // One reliable pipe, in take order. Keep the original GID, sequence, CDR.
  std::cout.put(tag).write(reinterpret_cast<const char *>(sample.publisher_gid.data), 16);
  for (int shift = 0; shift < 64; shift += 8) {
    std::cout.put(static_cast<char>(sample.publication_sequence_number >> shift));
  }
  for (int shift = 0; shift < 32; shift += 8) {
    std::cout.put(static_cast<char>(cdr.buffer_length >> shift));
  }
  std::cout.write(reinterpret_cast<const char *>(cdr.buffer), cdr.buffer_length).flush();
  if (!std::cout) {throw std::runtime_error("lost HOME reader");}
}
}  // namespace

int main(int argc, char **) try
{
  struct stat output{};
  const auto * range = std::getenv("ROS_AUTOMATIC_DISCOVERY_RANGE");
  if (argc != 1 || fstat(STDOUT_FILENO, &output) || !S_ISFIFO(output.st_mode) ||
    !range || std::string(range) != "LOCALHOST" || std::getenv("ROS_STATIC_PEERS") ||
    std::getenv("ROS_DISCOVERY_SERVER") || std::getenv("MOVEIT_OFFLINE_REPLAY"))
  {
    return 2;
  }
  rclcpp::init(0, nullptr);
  rclcpp::NodeOptions options;
  options.use_global_arguments(false).enable_rosout(false)
    .start_parameter_services(false).start_parameter_event_publisher(false);
  auto node = std::make_shared<rclcpp::Node>("moveit_home_capture", options);
  using Data = std::shared_ptr<rclcpp::SerializedMessage>;
  using Info = const rclcpp::MessageInfo &;
  bool mapped = false;
  size_t poses = 0;
  auto map = node->create_generic_subscription(
    "/map", "nav_msgs/msg/OccupancyGrid", rclcpp::QoS(1).reliable().transient_local(),
    [&](Data msg, Info info) {
      if (mapped) {throw std::runtime_error("map changed during HOME capture");}
      emit('M', *msg, info);
      mapped = true;
    });
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  while (rclcpp::ok() && !mapped) {executor.spin_once();}
  // Never consume a retained pose from before the stationary observation.
  auto amcl = node->create_generic_subscription(
    "/amcl_pose", "geometry_msgs/msg/PoseWithCovarianceStamped",
    rclcpp::QoS(10).reliable().durability_volatile(),
    [&](Data msg, Info info) {
      emit('P', *msg, info);
      ++poses;
    });
  while (rclcpp::ok() && poses < 5) {executor.spin_once();}
  rclcpp::shutdown();
  return poses == 5 ? 0 : 1;
} catch (const std::exception & error) {
  std::cerr << error.what() << '\n';
  return 1;
}
