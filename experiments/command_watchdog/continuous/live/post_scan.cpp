// Opt-in single scan source for isolated integration and calibration.
// No board, velocity, clearance or authorization interface.
#include "../self_scan.hpp"
#include <fstream>
#include <rclcpp/rclcpp.hpp>

using namespace moveit_guard::continuous;

int main(int argc, char ** argv) try {
  const auto args = rclcpp::init_and_remove_ros_arguments(argc, argv);
  const bool exclude_posts = args.size()==3 && args[2]=="--exclude-posts";
  if (args.size()!=2 && !exclude_posts)
    throw std::invalid_argument("expected measured profile and optional --exclude-posts");
  const bool inspection=exclude_posts && args[1]=="--inspection-bands";
  SelfGeometry profile;
  if (!inspection) {
    std::ifstream file(args[1]);
    profile=read_geometry(file);
    if (exclude_posts && !profile.classroom_bands)
      throw std::invalid_argument("--exclude-posts requires base_scan_mm_v2");
  } else {
    std::cerr<<"inspection only: --exclude-posts left=55..59/155..165 right=-57.5..-51.5/150..165\n";
  }
  using Laser=sensor_msgs::msg::LaserScan;
  auto node=std::make_shared<rclcpp::Node>("moveit_post_scan");
  const auto topics=node->get_node_topics_interface();
  const auto source=topics->resolve_topic_name("/moveit/scan_raw");
  const auto sink=topics->resolve_topic_name("/moveit/body_scan");
  const auto view=topics->resolve_topic_name("/moveit/visibility_scan");
  if (view==source || view==sink || source==sink || node->get_parameter("use_sim_time").as_bool())
    throw std::invalid_argument("invalid source or clock");
  auto publisher=node->create_publisher<Laser>("/moveit/body_scan",rclcpp::QoS(1));
  auto visibility=node->create_publisher<Laser>("/moveit/visibility_scan",rclcpp::QoS(1));
  Gid pinned;
  int64_t last=0;
  auto input=node->create_subscription<Laser>("/moveit/scan_raw", rclcpp::SensorDataQoS(),
    [&](Laser::ConstSharedPtr raw, const rclcpp::MessageInfo & info) {
      const auto id=ros_input::gid(info.get_rmw_message_info().publisher_gid);
      const auto pub=node->get_publishers_info_by_topic(source);
      if (pub.size()!=1 || node->count_publishers(sink)!=1 || node->count_publishers(view)!=1)
        throw std::runtime_error("missing or competing scan source");
      const auto & endpoint=pub.front().endpoint_gid();
      if (id!=Gid(reinterpret_cast<const char *>(endpoint.data()),endpoint.size()) ||
          (!pinned.empty() && id!=pinned))
        throw std::runtime_error("scan source changed");
      pinned=id;
      const auto stamp=ros_input::detail::stamp(raw->header);
      auto out=inspection ? inspection_views(*raw) : split_scan(*raw,profile,exclude_posts);
      const auto now=node->now().nanoseconds();
      if (stamp<=last || stamp>now || now-stamp>=180000000 ||
          (last && stamp-last>=180000000) || node->get_clock()->ros_time_is_active())
        throw std::runtime_error("stale, lost or reordered scan");
      last=stamp;
      if (inspection) {
        const auto before=ros_input::scan(*raw,false).raw_near_hits;
        const auto after=ros_input::scan(out.obstacles,false).raw_near_hits;
        std::cerr<<"inspection stamp="<<stamp<<" raw="<<before<<" masked="<<before-after
                 <<" remaining="<<after<<'\n';
      }
      publisher->publish(out.obstacles);
      visibility->publish(out.visibility);
    });
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
} catch (const std::exception & e) {
  std::cerr << "post_scan: " << e.what() << '\n';
  return 2;
}
