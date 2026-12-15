#include "backup_permit.hpp"
#include "checked_motion.hpp"
#include "scan_watch.hpp"
#include <nav2_behaviors/plugins/back_up.hpp>
#include <pluginlib/class_list_macros.hpp>

namespace airport_backup {
class GuardedBackUp : public nav2_behaviors::BackUp {
  using Result = nav2_behaviors::ResultStatus;
  using Status = nav2_behaviors::Status;
public:
  void onConfigure() override {
    BackUp::onConfigure();
    scan_ = std::make_unique<ScanWatch>(node_.lock());
  }

  void onCleanup() override {
    scan_.reset();
    BackUp::onCleanup();
  }

  Result onRun(const std::shared_ptr<const BackUpActionGoal> command) override {
    id_ = action_server_->get_current_goal_id();
    awaiting_permit_ = true;
    deadline_ = std::chrono::steady_clock::now() + heartbeat_limit;
    return BackUp::onRun(command);
  }

  Result onCycleUpdate() override {
    const auto now = std::chrono::steady_clock::now();
    CycleLock lock(/* nonblocking = */ true);
    if (authorized(lock, id_)) {
      if (!scan_->permits_backup()) {
        stopRobot();
        return {Status::FAILED, BackUpActionResult::COLLISION_AHEAD};
      }
      awaiting_permit_ = false;
      deadline_ = now + heartbeat_limit;
      // Includes the native costmap prediction, timeout and velocity publication.
      return checked_motion([this] { return BackUp::onCycleUpdate(); },
                            [this] { stopRobot(); });
    }
    if (!awaiting_permit_) stopRobot();
    // A paused permit owner must never pin the velocity thread at flock().
    // Brief contention can recover after zero, until the last grant expires.
    if ((awaiting_permit_ || lock.busy()) && now < deadline_)
      return {Status::RUNNING, BackUpActionResult::NONE};
    return {Status::FAILED, BackUpActionResult::TIMEOUT};
  }
private:
  std::unique_ptr<ScanWatch> scan_;
  UUID id_{};
  bool awaiting_permit_ = true;
  std::chrono::steady_clock::time_point deadline_;
};
}  // namespace airport_backup
PLUGINLIB_EXPORT_CLASS(airport_backup::GuardedBackUp, nav2_core::Behavior)
