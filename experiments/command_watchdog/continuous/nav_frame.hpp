// Serialized per-leg receiver. No approval, port selection or graph inference.
#pragma once
#include "feedback_join.hpp"

namespace moveit_guard::continuous::ros_input {
class NavFrame {
  const Binding expected_;
  FeedbackJoin feedback_;
  std::optional<Twist> velocity_;
  std::optional<Scan> scan_;
  bool failed_ = false;
  bool stopping_ = false;

  void begin() {
    if (failed_) throw std::invalid_argument("lost navigation input");
    failed_ = true;  // Exceptions permanently invalidate this leg.
  }

public:
  explicit NavFrame(const Binding & sources)
    : expected_(sources), feedback_(sources.sensors) {}

  FeedbackJoin & feedback() {return feedback_;}

  void velocity(const geometry_msgs::msg::TwistStamped & msg, const GoalEvidence & proof,
                const rmw_gid_t & from) {
    begin();
    if (velocity_ || stopping_ || proof.reserved != expected_.goal ||
        proof.expected_navigator != expected_.navigator || gid(from) != expected_.sender)
      throw std::invalid_argument("unconsumed or foreign velocity");
    velocity_ = command(msg, proof, from);
    failed_ = false;
  }

  void laser(const sensor_msgs::msg::LaserScan & msg, bool coverage, const rmw_gid_t & from) {
    begin();
    if (scan_ || gid(from) != expected_.laser)
      throw std::invalid_argument("unconsumed or foreign scan");
    scan_ = scan(msg, coverage);
    failed_ = false;
  }

  // The caller supplies current graph and interlock evidence, never cached data.
  // Return only complete frames. Propagate exceptions to serve_leg's fail path.
  Input observe(int64_t now, Input in, bool stopping) {
    begin();
    if (in.command || in.scan || in.sample || in.plan || in.active == stopping ||
        in.sources.goal != expected_.goal || in.sources.sender != expected_.sender ||
        in.sources.laser != expected_.laser || in.sources.navigator != expected_.navigator ||
        in.publishers != 1 || (stopping_ && !stopping) || (stopping && in.manual) ||
        !feedback_.take(now, in))
      throw std::invalid_argument("incomplete or conflicting navigation frame");
    stopping_ = stopping;
    in.scan = std::exchange(scan_, std::nullopt);
    if (stopping) velocity_.reset();
    else in.command = std::exchange(velocity_, std::nullopt);
    failed_ = false;
    return in;
  }
};
}  // namespace moveit_guard::continuous::ros_input
