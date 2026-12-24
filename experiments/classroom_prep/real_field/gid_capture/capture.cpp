// Read-only, local Jazzy BENCH. Only synthetic, per-run names are accepted.
#include <cstdlib>
#include <stdexcept>
#include <string>
#include <sys/socket.h>
#include <vector>

#include <rclcpp/rclcpp.hpp>

namespace
{
auto capture(char channel, int fd)
{
  return [channel, fd](
    std::shared_ptr<rclcpp::SerializedMessage> data, const rclcpp::MessageInfo & info)
    {
      // One packet per take. Never pair a graph lookup or second subscription
      // with a CDR payload by matching timestamps.
      const auto & sample = info.get_rmw_message_info();
      const auto & cdr = data->get_rcl_serialized_message();
      static_assert(RMW_GID_STORAGE_SIZE == 16, "Expected Jazzy GID width");
      if (sample.from_intra_process || !cdr.buffer_length || cdr.buffer_length > 8192) {
        throw std::runtime_error("invalid BENCH sample");
      }
      std::string frame(1, channel);
      frame.append(reinterpret_cast<const char *>(sample.publisher_gid.data), RMW_GID_STORAGE_SIZE);
      frame.append(reinterpret_cast<const char *>(cdr.buffer), cdr.buffer_length);
      if (send(fd, frame.data(), frame.size(), MSG_NOSIGNAL | MSG_DONTWAIT) !=
        static_cast<ssize_t>(frame.size()))
      {
        throw std::runtime_error("BENCH receiver unavailable");
      }
    };
}
}  // namespace

int main(int argc, char ** argv)
{
  const auto has = [](const char * key, const std::string & value) {
      const char * actual = std::getenv(key);
      return actual && value == actual;
    };
  if (argc != 3 || !has("ROS_DOMAIN_ID", "88") ||
    !has("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST") ||
    !has("RMW_IMPLEMENTATION", "rmw_fastrtps_cpp") || !has("SKIP_DEFAULT_XML", "1") ||
    std::getenv("ROS_STATIC_PEERS") || std::getenv("ROS_DISCOVERY_SERVER") ||
    std::getenv("FASTDDS_DEFAULT_PROFILES_FILE") || std::getenv("FASTRTPS_DEFAULT_PROFILES_FILE"))
  {
    return 2;
  }
  const std::string token(argv[1]);
  if (token.size() != 24 || token.find_first_not_of("0123456789abcdef") != std::string::npos) {
    return 2;
  }
  const int fd = std::stoi(argv[2]);
  rclcpp::init(0, nullptr);
  auto node = std::make_shared<rclcpp::Node>("capture", "/gid_bench_" + token);
  auto odom = node->create_generic_subscription(
    "sample_o", "nav_msgs/msg/Odometry", rclcpp::SensorDataQoS(), capture('o', fd));
  // Synthetic wire names only, including for velocity-shaped test samples.
  std::vector<rclcpp::GenericSubscription::SharedPtr> inputs;
  for (char key : std::string("p01234567")) {
    inputs.push_back(node->create_generic_subscription(
      std::string("sample_") + key, "action_msgs/msg/GoalStatusArray",
      rclcpp::QoS(1).reliable().transient_local(), capture(key, fd)));
  }
  for (char key : std::string("usf")) {
    inputs.push_back(node->create_generic_subscription(
      std::string("sample_") + key, "geometry_msgs/msg/TwistStamped",
      rclcpp::QoS(10), capture(key, fd)));
  }
  rclcpp::spin(node);
  rclcpp::shutdown();
}
