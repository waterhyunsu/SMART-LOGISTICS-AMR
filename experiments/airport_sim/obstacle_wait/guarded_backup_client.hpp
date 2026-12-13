#pragma once
#include "backup_permit.hpp"
#include <behaviortree_cpp/action_node.h>

namespace airport_backup {
// The ordinary and owned-stop senders retain Nav2's action handshake and cancel
// semantics. Only a live BT tick with a confirmed handle can authorize motion.
template<class Base>
class GuardedClient : public Base {
public:
  using Base::Base;

  BT::NodeStatus tick() override {
    const auto status = Base::tick();
    if (status != BT::NodeStatus::RUNNING) {
      permit_.revoke();
    } else if (!this->future_goal_handle_ && this->goal_handle_ &&
               !permit_.renew(this->goal_handle_->get_goal_id())) {
      halt();
      return BT::NodeStatus::FAILURE;
    }
    return status;
  }

  void halt() override {
    permit_.revoke();
    Base::halt();
  }
private:
  Permit permit_;
};
}  // namespace airport_backup
