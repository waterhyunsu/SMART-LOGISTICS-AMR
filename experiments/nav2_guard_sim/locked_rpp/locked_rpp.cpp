#include "gate.hpp"
#include <nav2_regulated_pure_pursuit_controller/regulated_pure_pursuit_controller.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <chrono>
#include <mutex>

namespace moveit_field {
using Base = nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController;
using Node = rclcpp_lifecycle::LifecycleNode;
using Array = action_msgs::msg::GoalStatusArray;
using Info = rclcpp::MessageInfo;
using Command = geometry_msgs::msg::TwistStamped;

namespace {
constexpr auto status_topic = "/navigate_to_pose/_action/status";
constexpr auto ready_topic = "/moveit/zero_ack_goal";
using Gid = std::array<uint8_t, RMW_GID_STORAGE_SIZE>;

int64_t wall_ns() {
  using namespace std::chrono;
  return duration_cast<nanoseconds>(system_clock::now().time_since_epoch()).count();
}

bool single(Node & node, const char * topic, const char * name, const char * type, Gid & pin) {
  const auto pubs = node.get_publishers_info_by_topic(topic);
  if (pubs.size() != 1) return false;
  const auto & p = pubs.front();
  if (p.node_name() != name || p.node_namespace() != "/" || p.topic_type() != type ||
      p.endpoint_gid() == Gid{}) return false;
  if (pin == Gid{}) pin = p.endpoint_gid();
  return pin == p.endpoint_gid();
}

bool matches(const Info & info, const Gid & pin) {
  const auto & gid = info.get_rmw_message_info().publisher_gid;
  return std::equal(pin.begin(), pin.end(), gid.data);
}
}  // namespace

class LockedRPP final : public Base {
  std::mutex mutex_;
  Gate gate_;
  Gid nav_{}, owner_{};
  rclcpp::Subscription<Array>::SharedPtr statuses_;
  rclcpp::Subscription<UUID>::SharedPtr ready_;

  bool connected() {
    auto node = node_.lock();
    return node &&
      single(*node, status_topic, "bt_navigator", "action_msgs/msg/GoalStatusArray", nav_) &&
      single(*node, ready_topic, "moveit_field_owner", "unique_identifier_msgs/msg/UUID", owner_) &&
      nav_ != owner_;
  }

  void close() {
    std::lock_guard<std::mutex> lock(mutex_);
    gate_.close();
  }

public:
  void configure(const Node::WeakPtr & parent, std::string name,
                 std::shared_ptr<tf2_ros::Buffer> tf,
                 std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap) override {
    Base::configure(parent, name, tf, costmap);
    const auto node = parent.lock();
    // No transient history. Both publishers must exist before goal dispatch.
    const auto qos = rclcpp::QoS(10).reliable().durability_volatile();
    statuses_ = node->create_subscription<Array>(status_topic, qos,
      [this](Array::ConstSharedPtr msg, const Info & info) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!connected() || !matches(info, nav_)) return gate_.close();
        gate_.status(msg->status_list);
      });
    ready_ = node->create_subscription<UUID>(ready_topic, qos,
      [this](UUID::ConstSharedPtr msg, const Info & info) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!connected() || !matches(info, owner_)) return gate_.close();
        gate_.ready(*msg, info.get_rmw_message_info().source_timestamp, wall_ns());
      });
  }

  Command computeVelocityCommands(const geometry_msgs::msg::PoseStamped & pose,
      const geometry_msgs::msg::Twist & velocity, nav2_core::GoalChecker * checker) override {
    const auto node = node_.lock();
    if (!node) {
      close();
      throw std::runtime_error("controller owner expired");
    }
    auto stop = [this, &node] {
      Command zero;
      zero.header.frame_id = costmap_ros_->getBaseFrameID();
      zero.header.stamp = node->now();
      return zero;
    };
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!connected()) gate_.close();
      if (!gate_.run(wall_ns())) return stop();
    }
    try {
      auto cmd = Base::computeVelocityCommands(pose, velocity, checker);
      std::lock_guard<std::mutex> lock(mutex_);
      if (!connected()) gate_.close();
      return gate_.run(wall_ns()) ? cmd : stop();
    } catch (...) {
      close();
      throw;
    }
  }

  // setPlan() remains RPP's normal replan path. End of the task is irreversible.
  bool cancel() override { close(); return true; }
  void reset() override { close(); Base::reset(); }
  void deactivate() override { close(); Base::deactivate(); }
  void cleanup() override {
    close();
    ready_.reset();
    statuses_.reset();
    Base::cleanup();
  }
};
}  // namespace moveit_field

PLUGINLIB_EXPORT_CLASS(moveit_field::LockedRPP, nav2_core::Controller)
