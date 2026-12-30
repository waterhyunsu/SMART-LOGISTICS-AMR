#pragma once
#include <algorithm>
#include <vector>
#include <action_msgs/msg/goal_status_array.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sys/socket.h>

namespace moveit_guard::continuous {
// Same DDS take as the motor-side intake. No reconstruction of writer GIDs
// or counters from the discovery graph or callback ordering.
class SensorFeed {
  int fd_=-1;
  static constexpr auto grid_topic="/moveit/observed_occupancy";
  rclcpp::SubscriptionBase::SharedPtr pose_, grid_, visibility_;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> stop_inputs_;

  template<class M>
  rclcpp::SubscriptionBase::SharedPtr listen(rclcpp::Node &node, const std::string &topic,
                                             bool retained=false) {
    rclcpp::QoS qos(10);
    qos.reliable();
    if (retained) qos.transient_local();
    else qos.durability_volatile();
    return node.create_subscription<M>(topic,qos,
      [this,topic](typename M::ConstSharedPtr msg,const rclcpp::MessageInfo &info) {
        forward(topic,*msg,info); // Propagate malformed metadata and failed sends.
      });
  }
public:
  bool attached() const {return fd_>=0;}
  void attach(int fd, rclcpp::Node *f75=nullptr, bool posts=false) {
    if (attached() || fd<0 || (posts && !f75)) throw std::invalid_argument("invalid sensor peer");
    fd_=fd;
    // Only action status has transient history. The consumer checks the goal UUID.
    if (f75) {
      pose_=listen<geometry_msgs::msg::PoseWithCovarianceStamped>(*f75,"/amcl_pose");
      grid_=listen<nav_msgs::msg::OccupancyGrid>(*f75,grid_topic);
      // Observe the entire stop path before dispatch. These callbacks only forward DDS takes.
      stop_inputs_.reserve(12);
      for (const auto *name : {"navigate_to_pose","follow_path","spin","backup","drive_on_heading",
                               "assisted_teleop","wait","dock_robot","undock_robot"})
        stop_inputs_.push_back(listen<action_msgs::msg::GoalStatusArray>(
            *f75,std::string("/")+name+"/_action/status",true));
      for (const auto *topic : {"/cmd_vel_nav","/cmd_vel_smoothed","/cmd_vel"})
        stop_inputs_.push_back(listen<geometry_msgs::msg::TwistStamped>(*f75,topic));
      // Post-filtered F75 uses an independent, source-pinned view. Never
      // infer visibility from the absence of an obstacle in the body scan.
      // Discovery can lag the parent. Register before the first sample.
      if (posts)
        visibility_=listen<sensor_msgs::msg::LaserScan>(*f75,"/moveit/visibility_scan");
    }
  }
  template<class M>
  void forward(const std::string &topic, const M &msg, const rclcpp::MessageInfo &info) {
    if (!attached() || topic=="/imu") return; // raw IMU validated locally
    static_assert(RMW_GID_STORAGE_SIZE==16);
    const auto &meta=info.get_rmw_message_info();
    const uint64_t seq=meta.publication_sequence_number;
    const auto &gid=meta.publisher_gid.data;
    if (!seq || seq==UINT64_MAX || meta.from_intra_process ||
        std::all_of(std::begin(gid),std::end(gid),[](uint8_t b){return !b;}))
      throw std::invalid_argument("missing DDS publisher or sequence");
    rclcpp::Serialization<M> codec;
    rclcpp::SerializedMessage data;
    codec.serialize_message(&msg,&data);
    const auto &cdr=data.get_rcl_serialized_message();
    const size_t limit=topic==grid_topic ? 128*1024 : 16*1024;
    if (!cdr.buffer_length || cdr.buffer_length>limit)
      throw std::invalid_argument("invalid sensor payload");
    std::string wire=topic+'\0';
    wire.append(reinterpret_cast<const char*>(gid),16);
    for (int n=0;n<8;++n) wire.push_back(static_cast<char>(seq>>(8*n)));
    wire.append(reinterpret_cast<const char*>(cdr.buffer),cdr.buffer_length);
    if (send(fd_,wire.data(),wire.size(),MSG_DONTWAIT|MSG_NOSIGNAL)!=ssize_t(wire.size()))
      throw std::runtime_error("sensor receiver unavailable");
  }
};
}
