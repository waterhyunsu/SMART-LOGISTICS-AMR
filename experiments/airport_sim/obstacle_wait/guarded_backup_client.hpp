#pragma once
#include "backup_permit.hpp"
#include <action_msgs/msg/goal_status.hpp>
#include <behaviortree_cpp/action_node.h>

namespace airport_backup {
// The ordinary and owned-stop senders retain Nav2's action handshake and cancel
// semantics. Only a live BT tick with a confirmed handle can authorize motion.
template<class Base>
class GuardedClient : public Base {
public:
  using Base::Base;

  BT::NodeStatus tick() override {
    using Goal = action_msgs::msg::GoalStatus;
    try {
      const auto status = Base::tick();
      if (status != BT::NodeStatus::RUNNING || this->future_goal_handle_ || !this->goal_handle_) {
        permit_.revoke();
        return status;
      }
      const auto state = this->goal_handle_->get_status();
      if (state != Goal::STATUS_ACCEPTED && state != Goal::STATUS_EXECUTING) {
        permit_.revoke();
      } else if (!permit_.renew(this->goal_handle_->get_goal_id())) {
        halt();
        return BT::NodeStatus::FAILURE;
      }
      return status;
    } catch (...) {
      permit_.revoke();
      throw;
    }
  }

  void halt() override {
    permit_.revoke();
    Base::halt();
  }
private:
  Permit permit_;
};
}  // namespace airport_backup
