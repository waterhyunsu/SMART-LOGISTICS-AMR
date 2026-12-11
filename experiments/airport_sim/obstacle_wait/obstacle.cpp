#include "scan.hpp"
#include <behaviortree_cpp/bt_factory.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>

class AirportScan : public BT::ConditionNode {
  using Scan = sensor_msgs::msg::LaserScan;
public:
  AirportScan(const std::string& name, const BT::NodeConfig& config)
  : BT::ConditionNode(name, config), node_(config.blackboard->get<rclcpp::Node::SharedPtr>("node")) {
    group_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
    rclcpp::SubscriptionOptions options;
    options.callback_group = group_;
    sub_ = node_->create_subscription<Scan>("scan", rclcpp::SensorDataQoS().keep_last(1),
      [this](Scan::ConstSharedPtr scan){ latest_ = scan; }, options);
    executor_.add_callback_group(group_, node_->get_node_base_interface());
  }
  static BT::PortsList providedPorts() { return {BT::InputPort<std::string>("require")}; }
  BT::NodeStatus tick() override {
    executor_.spin_some();
    const auto require = getInput<std::string>("require").value();
    auto view = View::unknown;
    if (latest_ && latest_->header.frame_id == "base_scan") {
      const auto age = (node_->now() - rclcpp::Time(latest_->header.stamp)).seconds();
      if (age >= 0 && age <= .65)
        view = sector(latest_->ranges, latest_->angle_min, latest_->angle_increment,
                      latest_->range_min, latest_->range_max, require == "rear_clear");
    }
    const bool ok = (require == "front_blocked" && view == View::blocked) ||
                    ((require == "rear_clear" || require == "front_clear") && view == View::clear);
    return ok ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  }
private:
  rclcpp::Node::SharedPtr node_;
  rclcpp::CallbackGroup::SharedPtr group_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  rclcpp::Subscription<Scan>::SharedPtr sub_;
  Scan::ConstSharedPtr latest_;
};
BT_REGISTER_NODES(factory) { factory.registerNodeType<AirportScan>("AirportScan"); }
