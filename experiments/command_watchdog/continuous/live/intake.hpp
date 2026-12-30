#pragma once
#include <sensor_msgs/msg/battery_state.hpp>
#include <rclcpp/rclcpp.hpp>
#include "../sdk_leg.hpp"
#include "../self_scan.hpp"
#include <map>
#include "sensor_feed.hpp"

namespace moveit_guard::continuous {
// Optional stationary comparison. Neither of the derived scans leaves this audit.
struct PostAudit {
  SelfGeometry profile;
  size_t matches=0, remaining=0, masked_rays=0, unscored_scans=0;

  void observe(const PostLaser &raw,unsigned near) {
    remaining+=near;
    try {
      const auto views=split_scan(raw,profile);
      for (size_t i=0;i<raw.ranges.size();++i) {
        if (std::isnan(raw.ranges[i])) continue;
        if (std::isnan(views.obstacles.ranges[i])) {
          ++matches;
          --remaining;
        }
        if (std::isnan(views.visibility.ranges[i])) ++masked_rays;
      }
    } catch (const std::invalid_argument &) {
      // Partial sweeps or no direct rays. Keep every raw near hit unresolved.
      ++unscored_scans;
    }
  }
};

// One serialized executor. No device access, ROS publishers or automatic approval.
class Intake {
  using Imu = sensor_msgs::msg::Imu;
  using Joint = sensor_msgs::msg::JointState;
  using Odom = nav_msgs::msg::Odometry;
  using Laser = sensor_msgs::msg::LaserScan;
  using Battery = sensor_msgs::msg::BatteryState;
  template<class M> struct Seen {typename M::ConstSharedPtr msg; rmw_gid_t sender{};};
  struct Group {
    Seen<Imu> raw, corrected;
    Seen<Joint> joints;
    Seen<Odom> odom;
    bool complete() const {return raw.msg && corrected.msg && joints.msg && odom.msg;}
  };
  rclcpp::Node & node_;
  bool audit_only_;
  std::optional<std::chrono::steady_clock::time_point> startup_end_;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subs_;
  std::map<int64_t, Group> pending_;
  std::map<std::string,Gid> ids_;
  std::map<std::string,int64_t> stamps_;
  Seen<Laser> laser_;
  bool failed_ = false, blocked_ = false;
  int64_t joined_ = 0;
  bool parked_scan_ = false;
  void fault(const std::string & why) {
    if (!failed_) RCLCPP_ERROR(node_.get_logger(),"live intake %s groups=%zu",why.c_str(),groups);
    failed_=true;
  }
  template<class M, class F> void listen(std::string topic, F store) {
    subs_.push_back(node_.create_subscription<M>(topic, rclcpp::SensorDataQoS(),
      [this,topic,store](typename M::ConstSharedPtr m, const rclcpp::MessageInfo & info) {
        try {
          const auto from = info.get_rmw_message_info().publisher_gid;
          const auto id = ros_input::gid(from);
          const auto t = ros_input::detail::stamp(m->header);
          const auto age = local_time().wall-t;
          const auto deadline=topic=="/scan" ? 500000000 : 180000000;
          if (ids_.emplace(topic,id).first->second != id) fault(topic+" source");
          if (t <= stamps_[topic]) fault(topic+" order");
          if (age < 0 || age >= deadline)
            fault(topic+" age_ns="+std::to_string(age));
          if (stamps_[topic] && local_time().wall-stamps_[topic]>=deadline)
            fault(topic+" previous expired");
          stamps_[topic] = t;
          if (audit_only_ && !startup_end_ && topic!="/scan" && topic!="/battery_state")
            startup_end_=std::chrono::steady_clock::now()+std::chrono::seconds(6);
          store(t, Seen<M>{m,from});
          if (!failed_) feed.forward(topic,*m,info);
          if (pending_.size()>4) {
            if (audit_only_ && !groups && !pending_.begin()->second.complete() &&
                startup_end_ && std::chrono::steady_clock::now()<*startup_end_) ++startup_partial;
            else fault(topic+" backlog");
            pending_.erase(pending_.begin());
          }
        } catch (...) {fault(topic+" invalid");}
      }));
  }
public:
  SensorFeed feed;
  size_t startup_partial=0, groups=0, scans=0, post_only=0, mixed_or_other=0;
  size_t post_boundary_points=0, other_points=0;
  explicit Intake(rclcpp::Node & node, bool audit_only=false, PostAudit *posts=nullptr)
      : node_(node), audit_only_(audit_only) {
    if (posts && !audit_only) throw std::invalid_argument("inspection only");
    listen<Imu>("/imu",[this](auto t,auto v){pending_[t].raw=v;});
    listen<Imu>("/moveit/imu_corrected",[this](auto t,auto v){pending_[t].corrected=v;});
    listen<Joint>("/joint_states",[this](auto t,auto v){pending_[t].joints=v;});
    listen<Odom>("/odom",[this](auto t,auto v){pending_[t].odom=v;});
    listen<Battery>("/battery_state",[this](auto,auto v){
      if (!v.msg->present || !v.msg->header.frame_id.empty() || !(v.msg->voltage >= 11.2f && v.msg->voltage <= 13.f)) fault("battery");
    });
    listen<Laser>("/scan",[this,posts](auto,auto v){
      const auto s = ros_input::scan(*v.msg,false);
      ++scans;
      if (s.raw_near_hits) {
        blocked_=true;
        // Point counts complement the two per-scan counters below.
        post_boundary_points+=s.post_boundary_hits;
        other_points+=s.raw_near_hits-s.post_candidates-s.post_boundary_hits;
        if (s.post_candidates == s.raw_near_hits) ++post_only;
        else ++mixed_or_other;
      }
      if (!audit_only_ && laser_.msg && !parked_scan_) fault("unconsumed scan");
      parked_scan_=false;
      laser_=v;
      if (posts) posts->observe(*v.msg,s.raw_near_hits);
    });
  }
  Intake(const Intake &)=delete;
  bool scan_at(int64_t stamp) const {
    return laser_.msg && ros_input::detail::stamp(laser_.msg->header)==stamp;
  }
  bool ready(int64_t stamp) const {
    const auto b=stamps_.find("/battery_state");
    return !failed_ && !blocked_ && !audit_only_ && pending_.size()==1 &&
      pending_.begin()->first==stamp && pending_.begin()->second.complete() &&
      b!=stamps_.end() && b->second==stamp && scans;
  }
  bool failed() const {return failed_;}
  bool blocked() const {return blocked_;}
  size_t streams() const {return ids_.size();}
  // Only the observation executable drains without a corresponding board read.
  void audit() {
    if (!audit_only_) throw std::logic_error("live input cannot audit");
    // Read-only audit may start before the IMU corrector. Count leading
    // fragments separately. Never discard a partial frame in join().
    while (!groups && startup_end_ && std::chrono::steady_clock::now()<*startup_end_ && pending_.size()>1 && !pending_.begin()->second.complete() &&
           std::any_of(pending_.begin(),pending_.end(),[](const auto & p){return p.second.complete();})) {
      ++startup_partial;
      pending_.erase(pending_.begin());
    }
    while (!pending_.empty() && pending_.begin()->second.complete()) {
      auto & g=pending_.begin()->second;
      ros_input::detail::require_imu(*g.raw.msg);
      ros_input::detail::require_imu(*g.corrected.msg);
      if (g.joints.msg->velocity.size()!=2 || g.joints.msg->velocity[0] ||
          g.joints.msg->velocity[1]) fault("wheel velocity");
      if (joined_ && pending_.begin()->first-joined_>=180000000) fault("group gap");
      joined_=pending_.begin()->first;
      ++groups;
      pending_.erase(pending_.begin());
    }
  }
  // Transition once, preserving every earlier veto, source and stamp.
  bool parked(int64_t stamp) const {
    return audit_only_ && !failed_ && !blocked_ && streams()==6 && groups>=4 &&
      pending_.empty() && joined_==stamp && stamps_.at("/battery_state")==stamp &&
      laser_.msg && local_time().wall>=stamps_.at("/scan") &&
      local_time().wall-stamps_.at("/scan")<500000000;
  }
  void activate(int64_t stamp) {
    if (!parked(stamp)) throw std::invalid_argument("stationary intake not ready");
    parked_scan_=true;
    audit_only_=false;
    groups=0;
  }
  // Consume only the exact board transaction. Caller independently supplies the
  // graph binding, active goal, collision coverage and field interlocks.
  Input join(ros_input::NavFrame & target, const ros_input::BoardRead & board,
             Input meta, bool covered, bool stopping) {
    if (!ready(board.stamp) || !covered || ids_.size()!=6 || groups ||
        pending_.size()!=1 || pending_.begin()->first!=board.stamp ||
        !pending_.begin()->second.complete()) {
      failed_=true;
      throw std::invalid_argument("missing live evidence");
    }
    failed_=true;
    const auto now=local_time().wall;
    for (const auto & [name, id] : ids_) {
      const auto pubs=node_.get_publishers_info_by_topic(node_.get_node_topics_interface()->resolve_topic_name(name));
      const auto age=now-stamps_.at(name);
      if (pubs.size()!=1 || age<0 || age>=(name=="/scan"?500000000:180000000))
        throw std::invalid_argument("sensor graph or age");
      const auto & gid=pubs.front().endpoint_gid();
      if (Gid(reinterpret_cast<const char *>(gid.data()),gid.size())!=id)
        throw std::invalid_argument("publisher changed");
    }
    auto & g=pending_.begin()->second;
    meta.unique_sensors=true; // All six graph checks above succeeded.
    auto & q=target.feedback();
    q.raw(*g.raw.msg,g.raw.sender);
    q.joints(*g.joints.msg,g.joints.sender);
    q.corrected(*g.corrected.msg,g.corrected.sender);
    q.odometry(*g.odom.msg,g.odom.sender);
    pending_.clear();
    if (laser_.msg) {
      target.laser(*laser_.msg,covered,laser_.sender);
      laser_={};
      parked_scan_=false;
    }
    if (stopping && meta.manual) throw std::invalid_argument("approval after revoke");
    failed_=false;
    return meta;
  }
};
}  // namespace moveit_guard::continuous
