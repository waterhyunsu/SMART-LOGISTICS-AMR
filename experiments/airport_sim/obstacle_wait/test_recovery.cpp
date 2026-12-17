// Exercise the production tree and Nav2 control nodes with deterministic action replies.
#include <behaviortree_cpp/bt_factory.h>
#include <chrono>
#include <cstdint>
#include <iostream>
#include <thread>
#include <stdexcept>

using BT::NodeStatus;

struct Scenario {
  unsigned failures = 8;
  int controller_error = 106;
  bool obstruction = true;
  int replan_error = 0;
  unsigned missing_drive_reply = 0;
  unsigned missing_plan_reply = 0;
  unsigned cancel_at_wait = 0;
  unsigned halts = 0;
  unsigned plans = 0;
  unsigned drives = 0;
  unsigned waits = 0;
  bool backup_possible = false;
  bool cancel_backup = false;
  bool lose_rear = false;
  unsigned blocked_plans = 0;
  unsigned backups = 0;
  unsigned backup_halts = 0;
};

class ControlledWait : public BT::StatefulActionNode {
public:
  ControlledWait(const std::string& name, const BT::NodeConfig& config, Scenario& scenario)
  : StatefulActionNode(name, config), scenario_(scenario) {}
  static BT::PortsList providedPorts() { return {BT::InputPort<int>("wait_duration")}; }

private:
  NodeStatus onStart() override {
    return ++scenario_.waits == scenario_.cancel_at_wait ? NodeStatus::RUNNING : NodeStatus::SUCCESS;
  }
  NodeStatus onRunning() override { return NodeStatus::RUNNING; }
  void onHalted() override { ++scenario_.halts; }
  Scenario& scenario_;
};

class ControlledBackup : public BT::StatefulActionNode {
public:
  ControlledBackup(const std::string& name, const BT::NodeConfig& config, Scenario& scenario)
  : StatefulActionNode(name, config), scenario_(scenario) {}
  static BT::PortsList providedPorts() {
    return {BT::InputPort<double>("backup_dist"), BT::InputPort<double>("backup_speed"),
            BT::InputPort<double>("time_allowance")};
  }
private:
  NodeStatus onStart() override {
    if (++scenario_.backups > 1) throw std::runtime_error("Reused the one backup for this goal");
    return NodeStatus::RUNNING;
  }
  NodeStatus onRunning() override { return NodeStatus::FAILURE; }
  void onHalted() override { ++scenario_.backup_halts; }
  Scenario& scenario_;
};

static void check(const std::string& xml, Scenario s, NodeStatus expected,
                  unsigned expected_drives, unsigned expected_waits) {
  BT::BehaviorTreeFactory factory;
  for (auto plugin : {"pipeline_sequence", "rate_controller"}) {
    factory.registerFromPlugin(std::string("libnav2_") + plugin + "_bt_node.so");
  }
  factory.registerSimpleAction("ComputePathToPose", [&](BT::TreeNode& node) {
    if (++s.plans == s.missing_plan_reply) {
      return NodeStatus::FAILURE;  // Nav2 goal acknowledgement timed out without a result.
    }
    uint16_t error = s.waits > 0 ? s.replan_error : 0;
    if (s.backup_possible && s.waits > s.blocked_plans) {
      ++s.blocked_plans;
      error = 208;  // Each stopped replan initially fails, the next poll opens the route.
    }
    node.setOutput("error_code_id", error);
    return error ? NodeStatus::FAILURE : NodeStatus::SUCCESS;
  }, {BT::InputPort<std::string>("goal"), BT::OutputPort<std::string>("path"),
      BT::InputPort<std::string>("planner_id"), BT::OutputPort<uint16_t>("error_code_id"),
      BT::InputPort<int>("server_timeout")});
  factory.registerSimpleAction("FollowPath", [&](BT::TreeNode& node) {
    if (++s.drives == s.missing_drive_reply) {
      return NodeStatus::FAILURE;
    }
    const bool blocked = s.drives <= s.failures;
    node.setOutput("error_code_id", static_cast<uint16_t>(blocked ? s.controller_error : 0));
    return blocked ? NodeStatus::FAILURE : NodeStatus::SUCCESS;
  }, {BT::InputPort<std::string>("path"), BT::InputPort<std::string>("controller_id"),
      BT::OutputPort<uint16_t>("error_code_id"), BT::InputPort<int>("server_timeout")});
  factory.registerSimpleCondition("AirportScan", [&](BT::TreeNode& node) {
    const auto require = node.getInput<std::string>("require").value();
    if (require == "rear_clear" && s.backup_possible && !(s.lose_rear && s.backups))
      return NodeStatus::SUCCESS;
    return s.obstruction && require == "front_blocked"
      ? NodeStatus::SUCCESS : NodeStatus::FAILURE;
  }, {BT::InputPort<std::string>("require")});
  factory.registerNodeType<ControlledWait>("Wait", std::ref(s));
  factory.registerNodeType<ControlledBackup>("AirportGuardedBackUp", std::ref(s));
  auto tree = factory.createTreeFromFile(xml);
  auto status = NodeStatus::RUNNING;
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(4);
  while (status == NodeStatus::RUNNING && std::chrono::steady_clock::now() < deadline) {
    status = tree.tickExactlyOnce();
    if (status == NodeStatus::RUNNING && s.cancel_backup && s.backups) {
      tree.haltTree();
      status = tree.rootNode()->status();
    } else if (status == NodeStatus::RUNNING && s.cancel_at_wait && s.waits == s.cancel_at_wait) {
      tree.haltTree();
      if (s.halts != 1) throw std::runtime_error("Goal cancellation did not halt the pending wait");
      status = tree.rootNode()->status();
    } else if (status == NodeStatus::RUNNING) {
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
  }
  std::cout << BT::toStr(status) << ": drives=" << s.drives << " waits=" << s.waits << '\n';
  if (s.backups != unsigned(s.backup_possible) || s.backup_halts != unsigned(s.lose_rear || s.cancel_backup))
    throw std::runtime_error("Unexpected backup attempt or halt count");
  if (status != expected || s.drives != expected_drives || s.waits != expected_waits) {
    throw std::runtime_error("Unexpected mission result or retry count");
  }
}

int main(int argc, char** argv) {
  if (argc != 2) return 2;
  Scenario repeated;
  check(argv[1], repeated, NodeStatus::SUCCESS, 9, 8);

  Scenario cancel = repeated;
  cancel.cancel_at_wait = 8;
  check(argv[1], cancel, NodeStatus::IDLE, 8, 8);

  Scenario no_drive_reply = repeated;
  no_drive_reply.missing_drive_reply = 2;
  check(argv[1], no_drive_reply, NodeStatus::FAILURE, 2, 1);

  Scenario no_plan_reply = repeated;
  no_plan_reply.missing_plan_reply = 3;
  check(argv[1], no_plan_reply, NodeStatus::FAILURE, 1, 1);
  no_plan_reply.replan_error = 208;  // Same lost response, this time during stationary polling.
  check(argv[1], no_plan_reply, NodeStatus::FAILURE, 1, 1);

  Scenario tf_failure = repeated;
  tf_failure.controller_error = 102;
  check(argv[1], tf_failure, NodeStatus::FAILURE, 1, 0);

  Scenario clear = repeated;
  clear.obstruction = false;
  check(argv[1], clear, NodeStatus::FAILURE, 1, 0);

  Scenario backup;
  backup.failures = 2;
  backup.backup_possible = true;
  check(argv[1], backup, NodeStatus::SUCCESS, 3, 2);
  backup.lose_rear = true;
  check(argv[1], backup, NodeStatus::SUCCESS, 3, 2);
  backup.lose_rear = false;
  backup.cancel_backup = true;
  check(argv[1], backup, NodeStatus::IDLE, 1, 1);

  Scenario planner_timeout = repeated;
  planner_timeout.replan_error = 207;
  check(argv[1], planner_timeout, NodeStatus::FAILURE, 1, 1);
}
