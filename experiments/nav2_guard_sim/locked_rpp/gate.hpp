#pragma once
#include <action_msgs/msg/goal_status_array.hpp>
#include <unique_identifier_msgs/msg/uuid.hpp>
#include <cstdint>
#include <vector>

namespace moveit_field {
using UUID = unique_identifier_msgs::msg::UUID;
using Status = action_msgs::msg::GoalStatus;
using Rows = std::vector<Status>;

class Gate {
  UUID goal_{};
  int64_t first_zero_ = 0;
  bool executing_ = false, running_ = false, retired_ = false;

public:
  void close() { retired_ = true; }

  void status(const Rows & rows) {
    if (retired_ || (rows.empty() && goal_ == UUID{})) return;
    if (rows.size() != 1) return close();
    const auto & s = rows.front();
    const auto & id = s.goal_info.goal_id;
    if (id == UUID{} || (goal_ != UUID{} && id != goal_)) return close();
    goal_ = id;
    if (s.status == Status::STATUS_ACCEPTED && !executing_) return;
    if (s.status != Status::STATUS_EXECUTING) return close();
    executing_ = true;
  }

  // One volatile observation from the board owner, never an approval.
  void ready(const UUID & id, int64_t source, int64_t now) {
    if (retired_ || running_ || !executing_ || !first_zero_ || id != goal_ ||
        source <= first_zero_ || source > now || now-source >= 180000000) return close();
    running_ = true;
  }

  bool run(int64_t now) {
    if (retired_ || !executing_) return false;
    if (!first_zero_) first_zero_ = now;
    return running_;
  }
};
}  // namespace moveit_field
