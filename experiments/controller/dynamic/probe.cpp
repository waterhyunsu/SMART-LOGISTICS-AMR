// Research only. The only velocity output is stdout to a kinematic simulator.
#include <chrono>
#include <iostream>
#include <cmath>
#include <sys/resource.h>
#include <pluginlib/class_loader.hpp>
#include <nav2_core/controller.hpp>
#include <nav2_core/controller_exceptions.hpp>
#include <nav2_core/goal_checker.hpp>
#include <nav2_util/lifecycle_node.hpp>

using Timer = std::chrono::steady_clock;
int main(int argc, char **argv) {
  pluginlib::ClassLoader<nav2_core::Controller> plugins("nav2_core", "nav2_core::Controller");
  pluginlib::ClassLoader<nav2_core::GoalChecker> checkers("nav2_core", "nav2_core::GoalChecker");
  rclcpp::init(argc, argv);
  auto node = std::make_shared<nav2_util::LifecycleNode>("bench");
  auto map = std::make_shared<nav2_costmap_2d::Costmap2DROS>("bench_grid");
  map->set_parameter(rclcpp::Parameter("global_frame", "map"));
  map->set_parameter(rclcpp::Parameter("robot_radius", 0.22));
  if (map->configure().id() != 2) return 3;
  auto grid = map->getCostmap();
  grid->resizeMap(120, 120, .05, 0., 0.);
  auto tf = map->getTfBuffer();
  auto checker = checkers.createSharedInstance("nav2_controller::SimpleGoalChecker");
  checker->initialize(node, "goal", map);
  auto ctrl = plugins.createSharedInstance(argv[1]);
  ctrl->configure(node, "FollowPath", tf, map);
  ctrl->activate();
  nav_msgs::msg::Path path;
  path.header.frame_id = "map";
  std::cout << "READY" << std::endl;
  double x,y,yaw,v,w;
  int n;
  while (std::cin >> x >> y >> yaw >> v >> w >> n) {
    if (n) {
      path.poses.clear();
      for (int i = 0; i < n; ++i) {
        double a;
        geometry_msgs::msg::PoseStamped p;
        p.header = path.header;
        std::cin >> p.pose.position.x >> p.pose.position.y >> a;
        p.pose.orientation.w = cos(a/2);
        p.pose.orientation.z = sin(a/2);
        path.poses.push_back(p);
      }
    }
    std::cin.get();
    grid->resizeMap(120, 120, .05, x-3, y-3);
    if (!std::cin.read(reinterpret_cast<char*>(grid->getCharMap()), 120*120)) return 2;
    geometry_msgs::msg::PoseStamped p;
    p.header.frame_id = "map";
    p.pose.position.x = x;
    p.pose.position.y = y;
    p.pose.orientation.w = cos(yaw/2);
    p.pose.orientation.z = sin(yaw/2);
    geometry_msgs::msg::TransformStamped tr;
    tr.header = p.header;
    tr.child_frame_id = "base_link";
    tr.transform.translation.x = x;
    tr.transform.translation.y = y;
    tr.transform.rotation = p.pose.orientation;
    tr.header.stamp = node->now();
    tf->setTransform(tr,"probe");
    geometry_msgs::msg::Twist vel, cmd;
    vel.linear.x = v;
    vel.angular.z = w;
    int status = 0;
    auto start = Timer::now();
    try {
      if (n) ctrl->setPlan(path);
      if (checker->isGoalReached(p.pose, path.poses.back().pose, vel)) status = 1;
      else cmd = ctrl->computeVelocityCommands(p, vel, checker.get()).twist;
    } catch (const nav2_core::NoValidControl &e) {
      status = -1;
    }
    double ms = std::chrono::duration<double,std::milli>(Timer::now()-start).count();
    rusage usage{};
    getrusage(RUSAGE_SELF, &usage);
    std::cout << status << " " << cmd.linear.x << " " << cmd.angular.z << " "
              << ms << " " << usage.ru_maxrss << " " << double(clock())/CLOCKS_PER_SEC << std::endl;
  }
  ctrl->deactivate();
  ctrl->cleanup();
  map->cleanup();
  rclcpp::shutdown();
}
