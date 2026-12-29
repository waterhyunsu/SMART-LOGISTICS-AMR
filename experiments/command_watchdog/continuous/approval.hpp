#pragma once
#include "session.hpp"
#include <stdexcept>

namespace moveit_guard::continuous {
// Serialized local owner only. No HTTP, network, ROS or persistent grant.
// This narrows an existing explicit approval. Session still checks the
// zero dwell, command age, identity, feedback, travel and stop conditions.
class LegApproval {
  const LegPlan plan_;
  bool spent_=false, retired_=false;
public:
  explicit LegApproval(const LegPlan & plan):plan_(plan) {
    if (!estimate_leg(plan_)) throw std::invalid_argument("invalid reservation");
  }
  LegApproval(const LegApproval &)=delete;

  bool granted() const { return spent_ && !retired_; }

  void check(const Input & frame, int64_t now, bool stopping) {
    if (stopping) retired_=true;
    if (stopping && !frame.manual && !frame.active && !frame.command) return;
    if (retired_) throw std::invalid_argument("retired approval");
    if (!frame.manual) return;
    retired_=true;
    const auto & a=*frame.manual;
    if (spent_ || a.goal!=plan_.goal_id || a.plan_id!=plan_.plan_id ||
        a.requested<=0 || now<a.requested || now-a.requested>=100000000 ||
        frame.sources.goal!=a.goal || !frame.active || !frame.localized ||
        !frame.unique_sensors || frame.publishers!=1 || !frame.clearance_ok ||
        !frame.watchdog_ok || !frame.interlocks_ok || !frame.board_ok ||
        !frame.telemetry_ok || !frame.torque_on || !frame.buttons_clear ||
        !frame.sample || frame.sample->velocity[0] || frame.sample->velocity[1] ||
        (frame.command && (frame.command->linear || frame.command->angular)) ||
        (frame.scan && (!frame.scan->coverage_ok || frame.scan->raw_near_hits)))
      throw std::invalid_argument("unverified approval");
    spent_=true;
    retired_=false;
  }
};
}  // namespace moveit_guard::continuous
