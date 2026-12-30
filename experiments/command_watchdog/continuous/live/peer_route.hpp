#pragma once
#include "field_proof.hpp"
#include <arpa/inet.h>

namespace moveit_guard::continuous {
// A transient-local Nav2 writer can retain the previous leg's result.
// A matching success is historical only. No active entry is allowed.
inline bool idle_peer_status(const action_msgs::msg::GoalStatusArray &msg,
                             const Goal &previous, int64_t opened) {
  if (msg.status_list.empty()) return true;
  if (previous==Goal{} || msg.status_list.size()!=1) return false;
  const auto &entry=msg.status_list.front();
  const auto &stamp=entry.goal_info.stamp;
  return entry.status==action_msgs::msg::GoalStatus::STATUS_SUCCEEDED &&
      entry.goal_info.goal_id.uuid==previous && stamp.sec>0 && stamp.nanosec<1000000000u &&
      int64_t{stamp.sec}*1000000000LL+stamp.nanosec<opened;
}

// Pin both publishers in either the isolated onboard graph or the one-peer
// graph. The caller must explicitly opt into onboard mode before opening I/O.
class PeerRoute {
  using Status=action_msgs::msg::GoalStatusArray;
  using Velocity=geometry_msgs::msg::TwistStamped;
  const Gid sender_,nav_;
  const Goal previous_;
  const int64_t opened_=local_time().wall;
  rclcpp::Subscription<Status>::SharedPtr status_;
  rclcpp::Subscription<Velocity>::SharedPtr commands_;
  bool unexpected_=false;

  static Gid id(const std::string &v) {
    auto bytes=field_uuid(v);
    return {reinterpret_cast<const char*>(bytes.data()),bytes.size()};
  }
  static std::string env(const char *key) {
    auto value=std::getenv(key);
    return value ? value : "";
  }
  static bool publisher(rclcpp::Node &node,const char *topic,const char *name,
                        const char *type,const Gid &expected) {
    const auto pubs=node.get_publishers_info_by_topic(topic);
    if (pubs.empty()) return false;
    const auto &p=pubs.front();
    const auto &gid=p.endpoint_gid();
    if (pubs.size()!=1 || Gid(reinterpret_cast<const char*>(gid.data()),gid.size())!=expected)
      throw std::runtime_error("unexpected publisher count or GID on "+std::string(topic));
    // Fast DDS can discover an endpoint before its ROS node metadata.
    // Only the pre-open wait tolerates an unresolved name. All checks
    // after the first match use ready() as a hard per-cycle requirement.
    return p.node_name()==name && p.node_namespace()=="/" && p.topic_type()==type;
  }
public:
  PeerRoute(const std::string &sender,const std::string &nav,const Goal &previous={},bool onboard=false):
      sender_(id(sender)),nav_(id(nav)),previous_(previous) {
    const auto domain=env("ROS_DOMAIN_ID");
    in_addr addr{};
    if (sender_==nav_ ||
        domain.empty() || domain.size()>3 || domain.find_first_not_of("0123456789")!=std::string::npos ||
        std::stoi(domain)<1 || std::stoi(domain)>232 ||
        env("RMW_IMPLEMENTATION")!="rmw_fastrtps_cpp" || env("SKIP_DEFAULT_XML")!="1" ||
        getenv("FASTRTPS_DEFAULT_PROFILES_FILE") || getenv("FASTDDS_DEFAULT_PROFILES_FILE") ||
        getenv("FASTDDS_ENVIRONMENT_FILE"))
      throw std::invalid_argument("expected dedicated DDS domain");
    if (onboard) {
      if (getenv("ROS_STATIC_PEERS") || env("ROS_AUTOMATIC_DISCOVERY_RANGE")!="LOCALHOST" ||
          getenv("ROS_DISCOVERY_SERVER") || getenv("ROS_LOCALHOST_ONLY") || getenv("ROS_NAMESPACE") ||
          getenv("MOVEIT_FIELD_PTY") || getenv("MOVEIT_OFFLINE_REPLAY") || getenv("MOVEIT_IMU_TRIAL") ||
          env("ROS_DISTRO")!="jazzy" || env("TURTLEBOT3_MODEL")!="waffle_pi" || env("LDS_MODEL")!="LDS-02")
        throw std::invalid_argument("isolated onboard graph required");
      return;
    }
    if (inet_pton(AF_INET,env("ROS_STATIC_PEERS").c_str(),&addr)!=1)
      throw std::invalid_argument("expected dedicated static peer");
    const uint32_t ip=ntohl(addr.s_addr);
    if (!(ip>>24==10 || ip>>20==0xac1 || ip>>16==0xc0a8))
      throw std::invalid_argument("private peer required");
  }
  void watch(rclcpp::Node &node) {
    status_=node.create_subscription<Status>("/navigate_to_pose/_action/status",
        rclcpp::QoS(10).transient_local(),
        [this](Status::ConstSharedPtr m,const rclcpp::MessageInfo &info) {
          if (ros_input::gid(info.get_rmw_message_info().publisher_gid)!=nav_ ||
              !idle_peer_status(*m,previous_,opened_)) unexpected_=true;
        });
    commands_=node.create_subscription<Velocity>("/cmd_vel",5,
        [this](Velocity::ConstSharedPtr){unexpected_=true;});
  }
  bool ready(rclcpp::Node &node) const {
    if (unexpected_ || node.count_publishers("/clock"))
      throw std::runtime_error("command, goal or simulated time before reservation");
    return publisher(node,"/cmd_vel","collision_monitor","geometry_msgs/msg/TwistStamped",sender_)
      && publisher(node,"/navigate_to_pose/_action/status","bt_navigator",
                   "action_msgs/msg/GoalStatusArray",nav_)
      && commands_->get_publisher_count()==1 && status_->get_publisher_count()==1;
  }
  void handoff(const Binding &binding) {
    if (unexpected_ || previous_==binding.goal || sender_!=binding.sender || nav_!=binding.navigator)
      throw std::runtime_error("changed peer at handoff");
    commands_.reset();
    status_.reset();
  }
};
}
