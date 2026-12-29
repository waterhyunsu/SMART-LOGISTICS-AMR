// Stationary intake only. No serial device, velocity output or approval source.
#include "nav_owner.hpp"
#include <iostream>
int main() {
  rclcpp::init(0,nullptr);
  auto n=std::make_shared<rclcpp::Node>("moveit_stationary_intake");
  moveit_guard::continuous::Intake input(*n,true);
  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(n);
  const auto until=std::chrono::steady_clock::now()+std::chrono::seconds(23);
  while (rclcpp::ok() && std::chrono::steady_clock::now()<until) {
    exec.spin_once(std::chrono::milliseconds(20));
    input.audit();
    if (n->count_publishers("/cmd_vel") || n->count_publishers("/clock")) return 2;
  }
  std::cout<<"streams="<<input.streams()<<" groups="<<input.groups<<" scans="<<input.scans
           <<" post_only="<<input.post_only<<" other="<<input.mixed_or_other
           <<" post_boundary_points="<<input.post_boundary_points<<" other_points="<<input.other_points
           <<" startup_partial="<<input.startup_partial<<" failed="<<input.failed()<<" blocked="<<input.blocked()<<" authorized=false\n";
  rclcpp::shutdown();
  return input.failed() || !input.groups || !input.scans || input.streams()!=6 ? 1 : 0;
}
