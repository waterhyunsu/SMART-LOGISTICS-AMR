// Deterministic sensor and permit checks. No ROS initialization, node, or action server.
#include "checked_motion.hpp"
#include "guarded_backup_client.hpp"
#include "scan_watch.hpp"
#include <action_msgs/msg/goal_status.hpp>
#include <filesystem>
#include <iostream>
#include <stdexcept>
#include <thread>

using namespace airport_backup;
using GoalStatus = action_msgs::msg::GoalStatus;

namespace {
int failures = 0;
void check(bool satisfied, const char *message) {
  if (!satisfied) { ++failures; std::cerr << message << '\n'; }
}

void scans() {
  const rclcpp::Time now(10, 0, RCL_ROS_TIME);
  Scan scan;
  scan.header.frame_id = "base_scan";
  scan.header.stamp = now;
  scan.angle_increment = 2 * M_PI / 360;
  scan.range_min = .01;
  scan.range_max = 20;
  scan.ranges.assign(360, INFINITY);
  scan.ranges[180] = .60f;
  scan.ranges[0] = .95f;
  check(!scan_permits_backup(&scan, now), "0.95 m is not below the front threshold");
  scan.ranges[0] = std::nextafter(.95f, 0.f);
  check(scan_permits_backup(&scan, now), "valid boundary sample denied");
  scan.ranges[180] = std::nextafter(.60f, 0.f);
  check(!scan_permits_backup(&scan, now), "rear below 0.60 m accepted");
  scan.ranges[180] = INFINITY;
  scan.header.stamp = rclcpp::Time(9, 350000000, RCL_ROS_TIME);
  check(scan_permits_backup(&scan, now), "650 ms scan denied");
  --scan.header.stamp.nanosec;
  check(!scan_permits_backup(&scan, now), "stale scan accepted");
  scan.header.stamp.nanosec = 1000000000;
  check(!scan_permits_backup(&scan, now), "malformed sensor stamp accepted");
  scan.header.stamp = now;
  scan.range_max = INFINITY;
  check(!scan_permits_backup(&scan, now), "infinite maximum range accepted");
}

struct Handle {
  UUID id{};
  int8_t status = GoalStatus::STATUS_ACCEPTED;
  int8_t get_status() const { return status; }
  const UUID& get_goal_id() const { return id; }
};

struct FakeAction {
  std::shared_ptr<Handle> goal_handle_ = std::make_shared<Handle>();
  bool future_goal_handle_ = false;
  bool fail = false;
  BT::NodeStatus status = BT::NodeStatus::RUNNING;
  virtual BT::NodeStatus tick() {
    if (fail) throw std::runtime_error("action interrupted");
    return status;
  }
  virtual void halt() {}
};

void permits() {
  GuardedClient<FakeAction> client;
  const UUID id = client.goal_handle_->id;
  const auto allowed = [&]() { return authorized(CycleLock{}, id); };
  client.future_goal_handle_ = true;
  client.tick();
  check(!allowed(), "goal without acknowledgement received a permit");
  client.future_goal_handle_ = false;
  client.tick();
  check(allowed(), "acknowledged goal not authorized");
  client.future_goal_handle_ = true;
  client.tick();
  check(!allowed(), "pending acknowledgement retained prior permit");
  client.future_goal_handle_ = false;
  client.tick();
  check(allowed(), "new acknowledgement lost a permit");
  client.goal_handle_->status = GoalStatus::STATUS_CANCELING;
  client.tick();
  check(!allowed(), "canceling handle retained a permit");
  client.halt();
  client.goal_handle_->status = GoalStatus::STATUS_EXECUTING;
  client.tick();
  check(allowed(), "active acknowledged handle denied a permit");
  client.fail = true;
  bool propagated = false;
  try { client.tick(); } catch (const std::runtime_error&) { propagated = true; }
  check(propagated && !allowed(), "failed BT tick retained a live permit or hid an exception");
  client.fail = false;
  client.tick();
  check(allowed(), "missing permit before halt");
  client.halt();
  check(!allowed(), "halt retained a permit");
  for (auto terminal : {BT::NodeStatus::SUCCESS, BT::NodeStatus::FAILURE}) {
    client.status = BT::NodeStatus::RUNNING;
    client.tick();
    check(allowed(), "missing permit before terminal result");
    client.status = terminal;
    client.tick();
    check(!allowed(), "terminal result retained a permit");
  }
  client.status = BT::NodeStatus::RUNNING;
  client.tick();
  check(allowed(), "missing permit before expiry");
  std::this_thread::sleep_for(heartbeat_limit + std::chrono::milliseconds(20));
  check(!allowed(), "expired heartbeat retained a permit");
  check(client.tick() == BT::NodeStatus::FAILURE && !allowed(),
        "late heartbeat reopened expired permission");
}

void motion_exception() {
  int stops = 0;
  bool propagated = false;
  try {
    checked_motion([]() -> nav2_behaviors::ResultStatus { throw std::runtime_error("TF error"); },
                   [&] { ++stops; });
  } catch (const std::runtime_error&) { propagated = true; }
  check(propagated && stops == 1, "native exception did not stop before propagation");
}
}

int main() {
  char directory[] = "airport-guard-offline-XXXXXX";
  if (!mkdtemp(directory) || setenv("MOVEIT_AIRPORT_BACKUP_PERMITS", directory, 1)) return 2;
  scans();
  permits();
  motion_exception();
  std::filesystem::remove_all(directory);
  return failures ? 1 : 0;
}
