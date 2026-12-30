#pragma once
#include "owner.hpp"
#include <functional>

namespace moveit_guard::continuous {
struct Visibility {
  Goal goal{}, plan_id{};
  int64_t observed_ns{};
  bool covered{};
  std::optional<int64_t> decision_ns{};
  int64_t lifecycle_ns{};
  bool current(int64_t now) const {
    if (decision_ns) return FieldTimes{observed_ns,*decision_ns,lifecycle_ns}.current(now);
    return observed_ns>0 && observed_ns<=now && now-observed_ns<100000000;
  }
};

// Evidence must come from the local supervisor, never from command messages.
// The pump publishes the exact read and services all callbacks serially.
// A missing callback, stale lease or queue overrun fails the reservation.
struct FieldEvidence {
  Visibility view;
  bool localized{}, interlocks{}, watchdog{}, active{};
  std::optional<Approval> grant;
};
class NavOwner {
  using Status=action_msgs::msg::GoalStatusArray;
  using Velocity=geometry_msgs::msg::TwistStamped;
public:
  using Pump=std::function<FieldEvidence(const ros_input::BoardRead &,uint64_t,bool)>;
private:
  rclcpp::Node & node_;
  const Binding expected_;
  Pump pump_;
  FieldEvidence evidence_;
  bool failed_=false;
  int64_t last_velocity_=0;
  Status::ConstSharedPtr status_;
  Velocity::ConstSharedPtr velocity_;
  rmw_gid_t nav_{}, sender_{};
  rclcpp::Subscription<Status>::SharedPtr statuses_;
  rclcpp::Subscription<Velocity>::SharedPtr commands_;
  static constexpr auto action="/navigate_to_pose/_action/status";
  static constexpr auto cmd="/cmd_vel";

  void require_publisher(const std::string & topic,const Gid & expected) {
    auto publishers=node_.get_publishers_info_by_topic(node_.get_node_topics_interface()->resolve_topic_name(topic));
    if (publishers.size()!=1) throw std::invalid_argument("missing or competing publisher");
    const auto & id=publishers.front().endpoint_gid();
    if (Gid(reinterpret_cast<const char *>(id.data()),id.size())!=expected)
      throw std::invalid_argument("unexpected navigation endpoint");
  }
public:
  NavOwner(rclcpp::Node & node,Binding expected,Pump pump)
    :node_(node),expected_(std::move(expected)),pump_(std::move(pump)) {
    statuses_=node_.create_subscription<Status>(action,rclcpp::QoS(10).transient_local(),
      [this](Status::ConstSharedPtr msg,const rclcpp::MessageInfo & info) {
        nav_=info.get_rmw_message_info().publisher_gid;
        if (ros_input::gid(nav_)!=expected_.navigator || velocity_) failed_=true;
        status_=msg;
      });
    commands_=node_.create_subscription<Velocity>(cmd,rclcpp::QoS(5),
      [this](Velocity::ConstSharedPtr msg,const rclcpp::MessageInfo & info) {
        sender_=info.get_rmw_message_info().publisher_gid;
        if (ros_input::gid(sender_)!=expected_.sender || velocity_ || !status_) failed_=true;
        velocity_=msg;
      });
  }
  NavOwner(const NavOwner &)=delete;
  bool velocity_at(int64_t stamp) const {
    return velocity_ && ros_input::detail::stamp(velocity_->header)==stamp;
  }
  Input collect(const ros_input::BoardRead & read,uint64_t seq,bool stopping,
                ros_input::NavFrame & receiver) {
    evidence_=pump_(read,seq,stopping);
    if (failed_ || !status_ || evidence_.active==stopping ||
        (stopping && evidence_.grant) || node_.count_publishers("/clock"))
      throw std::invalid_argument("navigation stream conflict");
    require_publisher(action,expected_.navigator);
    require_publisher(cmd,expected_.sender);
    const ros_input::GoalEvidence proof{expected_.goal,expected_.navigator,nav_,*status_};
    if (!stopping) {
      ros_input::require_executing(proof,local_time().wall);
      if (velocity_) {
        receiver.velocity(*velocity_,proof,sender_);
        last_velocity_=ros_input::detail::stamp(velocity_->header);
        velocity_.reset();
      }
    } else if (velocity_) {
      last_velocity_=ros_input::trailing_zero(*velocity_,proof,sender_,expected_.sender,
                                              last_velocity_,local_time().wall);
      velocity_.reset();
    }
    Input meta;
    meta.sources=expected_; // Intake.join and FeedbackJoin check each GID against this binding.
    meta.publishers=1;
    meta.active=evidence_.active;
    meta.watchdog_ok=evidence_.watchdog;
    meta.interlocks_ok=evidence_.interlocks;
    meta.localized=evidence_.localized;
    meta.clearance_ok=evidence_.view.covered;
    return meta;
  }
  Visibility clearance() const {return evidence_.view;}
  std::optional<Approval> take_local_approval() {
    return std::exchange(evidence_.grant,std::nullopt);
  }
};
} // namespace moveit_guard::continuous
