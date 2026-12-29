#pragma once
#include <rclcpp/rclcpp.hpp>
#include <sys/socket.h>

namespace moveit_guard::continuous {
// Same DDS take as the motor-side intake. No reconstruction of writer GIDs
// or counters from the discovery graph or callback ordering.
class SensorFeed {
  int fd_=-1;
public:
  bool attached() const {return fd_>=0;}
  void attach(int fd) {
    if (attached() || fd<0) throw std::invalid_argument("invalid sensor peer");
    fd_=fd;
  }
  template<class M>
  void forward(const std::string &topic, const M &msg, const rclcpp::MessageInfo &info) {
    if (!attached() || topic=="/imu") return; // raw IMU validated locally
    static_assert(RMW_GID_STORAGE_SIZE==16);
    const auto &meta=info.get_rmw_message_info();
    const uint64_t seq=meta.publication_sequence_number;
    if (!seq || seq==UINT64_MAX || meta.from_intra_process)
      throw std::invalid_argument("missing DDS sequence");
    rclcpp::Serialization<M> codec;
    rclcpp::SerializedMessage data;
    codec.serialize_message(&msg,&data);
    const auto &cdr=data.get_rcl_serialized_message();
    if (!cdr.buffer_length || cdr.buffer_length>16384)
      throw std::invalid_argument("invalid sensor payload");
    std::string wire=topic+'\0';
    wire.append(reinterpret_cast<const char*>(meta.publisher_gid.data),16);
    for (int n=0;n<8;++n) wire.push_back(static_cast<char>(seq>>(8*n)));
    wire.append(reinterpret_cast<const char*>(cdr.buffer),cdr.buffer_length);
    if (send(fd_,wire.data(),wire.size(),MSG_DONTWAIT|MSG_NOSIGNAL)!=ssize_t(wire.size()))
      throw std::runtime_error("sensor receiver unavailable");
  }
};
}
