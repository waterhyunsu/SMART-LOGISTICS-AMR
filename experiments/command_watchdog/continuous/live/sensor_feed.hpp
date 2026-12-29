#pragma once
#include <algorithm>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sys/socket.h>

namespace moveit_guard::continuous {
// Same DDS take as the motor-side intake. No reconstruction of writer GIDs
// or counters from the discovery graph or callback ordering.
class SensorFeed {
  int fd_=-1;
  static constexpr auto grid_topic="/moveit/observed_occupancy";
  rclcpp::SubscriptionBase::SharedPtr pose_, grid_;

  template<class M>
  rclcpp::SubscriptionBase::SharedPtr listen(rclcpp::Node &node, const std::string &topic) {
    // Only a new take on this reservation can supply a publisher and sequence.
    return node.create_subscription<M>(topic,rclcpp::QoS(10).reliable().durability_volatile(),
      [this,topic](typename M::ConstSharedPtr msg,const rclcpp::MessageInfo &info) {
        forward(topic,*msg,info); // Propagate malformed metadata and failed sends.
      });
  }
public:
  bool attached() const {return fd_>=0;}
  void attach(int fd, rclcpp::Node *f75=nullptr) {
    if (attached() || fd<0) throw std::invalid_argument("invalid sensor peer");
    fd_=fd;
    // Register after the parent has attached, without transient history.
    if (f75) {
      pose_=listen<geometry_msgs::msg::PoseWithCovarianceStamped>(*f75,"/amcl_pose");
      grid_=listen<nav_msgs::msg::OccupancyGrid>(*f75,grid_topic);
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
