#include "scan_watch.hpp"
#include "guarded_backup_client.hpp"
#include <nav2_behavior_tree/plugins/action/back_up_action.hpp>
#include <behaviortree_cpp/bt_factory.h>

class AirportScan : public BT::ConditionNode {
public:
  AirportScan(const std::string& name, const BT::NodeConfig& config)
  : BT::ConditionNode(name, config), watch_(config.blackboard->get<rclcpp::Node::SharedPtr>("node")) {}

  static BT::PortsList providedPorts() { return {BT::InputPort<std::string>("require")}; }
  BT::NodeStatus tick() override {
    const auto require = getInput<std::string>("require").value();
    const auto view = watch_.read(require == "rear_clear");
    const bool ok = (require == "front_blocked" && view == View::blocked) ||
                    ((require == "rear_clear" || require == "front_clear") && view == View::clear);
    return ok ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  }
private:
  airport_backup::ScanWatch watch_;
};
using GuardedBackupBT = airport_backup::GuardedClient<nav2_behavior_tree::BackUpAction>;
BT_REGISTER_NODES(factory) {
  factory.registerNodeType<AirportScan>("AirportScan");
  factory.registerBuilder<GuardedBackupBT>("AirportGuardedBackUp",
    [](const std::string& name, const BT::NodeConfig& config) {
      return std::make_unique<GuardedBackupBT>(name, "backup", config);
    });
}
