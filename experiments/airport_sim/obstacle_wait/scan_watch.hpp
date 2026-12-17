// Shared by the BT condition and the behavior server at the point of motion.
#pragma once
#include "scan.hpp"
#include <utility>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>

namespace airport_backup {
using Scan = sensor_msgs::msg::LaserScan;

inline View scan_sector(const Scan* scan, const rclcpp::Time& now, bool rear) {
  if (!scan || scan->header.frame_id != "base_scan" ||
      scan->header.stamp.sec < 0 || scan->header.stamp.nanosec >= 1000000000U)
    return View::unknown;
  const auto age = now - rclcpp::Time(scan->header.stamp, now.get_clock_type());
  if (age.nanoseconds() < 0 || age.seconds() > .65) return View::unknown;
  return sector(scan->ranges, scan->angle_min, scan->angle_increment,
                scan->range_min, scan->range_max, rear);
}

inline bool scan_permits_backup(const Scan* scan, const rclcpp::Time& now) {
  return scan_sector(scan, now, false) == View::blocked &&
         scan_sector(scan, now, true) == View::clear;
}

class ScanWatch {
public:
  template<class Node>
  explicit ScanWatch(const std::shared_ptr<Node>& node) : clock_(node->get_clock()) {
    group_ = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
    rclcpp::SubscriptionOptions options;
    options.callback_group = group_;
    subscription_ = node->template create_subscription<Scan>("scan", rclcpp::SensorDataQoS().keep_last(1),
      [this](Scan::ConstSharedPtr msg) { latest_ = std::move(msg); }, options);
    executor_.add_callback_group(group_, node->get_node_base_interface());
  }

  View read(bool rear) {
    executor_.spin_some();
    return scan_sector(latest_.get(), clock_->now(), rear);
  }

  bool permits_backup() {
    executor_.spin_some();
    return scan_permits_backup(latest_.get(), clock_->now());
  }

private:
  rclcpp::Clock::SharedPtr clock_;
  rclcpp::CallbackGroup::SharedPtr group_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  rclcpp::Subscription<Scan>::SharedPtr subscription_;
  Scan::ConstSharedPtr latest_;
};
}  // namespace airport_backup
