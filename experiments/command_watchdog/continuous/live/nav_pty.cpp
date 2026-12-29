// Local ROS graph and virtual serial device only. No hardware path.
// The actual navigator owns the action status. Velocity and lidar are fixtures.
#include "board_pump.hpp"
#include "turtlebot3_node/dynamixel_sdk_wrapper.hpp"
#include "turtlebot3_node/odometry.hpp"
#include <unistd.h>
#include <iostream>
#include <regex>
using namespace moveit_guard::continuous;
namespace {
using Velocity=geometry_msgs::msg::TwistStamped;
using Laser=sensor_msgs::msg::LaserScan;
Goal parse(const std::string & s) {
  if (!std::regex_match(s,std::regex("[0-9a-f]{32}"))) throw std::invalid_argument("uuid");
  Goal id{};
  for (size_t i=0;i<id.size();++i) id[i]=std::stoi(s.substr(2*i,2),nullptr,16);
  if (id==Goal{}) throw std::invalid_argument("empty uuid");
  return id;
}
struct Local {
  rclcpp::Node & node;
  const LegPlan & leg;
  const int grants;
  const std::string prefix;
  rclcpp::Publisher<Velocity>::SharedPtr speed=node.create_publisher<Velocity>("virtual_twist",5);
  rclcpp::Publisher<Laser>::SharedPtr laser=node.create_publisher<Laser>("scan",5);
  Gid endpoint(const std::string & suffix) {
    const auto list=node.get_publishers_info_by_topic(prefix+"/"+suffix);
    if (list.size()!=1) throw std::invalid_argument("expected unique "+suffix);
    const auto & id=list.front().endpoint_gid();
    return Gid(reinterpret_cast<const char *>(id.data()),id.size());
  }
  void prepare(rclcpp::executors::SingleThreadedExecutor & exec) {
    const auto until=local_time().mono+300000000;
    while (local_time().mono<until) exec.spin_once(std::chrono::milliseconds(5));
    std::cerr<<"READY "<<link_hex(endpoint("navigate_to_pose/_action/status"))<<std::endl;
  }
  bool granted=false;
  void observe(const ros_input::BoardRead & read,uint64_t seq,bool stopping) {
    Laser l;
    l.header.stamp=rclcpp::Time(read.stamp);
    l.header.frame_id="base_scan";
    l.angle_increment=2*std::acos(-1.)/360;
    l.angle_max=359*l.angle_increment;
    l.range_min=.16;l.range_max=6;l.ranges.assign(360,2.f);
    laser->publish(l);
    if (!stopping) {
      Velocity v;
      v.header.stamp=l.header.stamp;v.header.frame_id="base_link";
      v.twist.linear.x=seq>=68 ? .03 : 0.;
      speed->publish(v);
    }
  }
  FieldEvidence evidence(const ros_input::BoardRead & b,uint64_t,bool stopping) {
    FieldEvidence e;
    e.view={leg.goal_id,leg.plan_id,b.read_at,true};
    e.interlocks=e.watchdog=e.localized=true;
    e.active=!stopping;
    char data[128];
    auto n=recv(grants,data,sizeof(data),MSG_DONTWAIT|MSG_TRUNC);
    if (n<0 && (errno==EAGAIN || errno==EWOULDBLOCK)) return e;
    if (n<=0 || n>ssize_t(sizeof(data)) || granted || stopping)
      throw std::invalid_argument("closed or repeated grant");
    std::istringstream packet(std::string(data,n));
    std::string goal,plan;
    int64_t stamp;
    if (!(packet>>goal>>plan>>stamp) || !packet.eof())
      throw std::invalid_argument("invalid local grant");
    e.grant=Approval{parse(goal),stamp,parse(plan)};
    granted=true;
    return e;
  }
};
}
int main(int argc,char **argv) try {
  const char * path=ttyname(0);
  if (argc!=5 || !path || std::string(path).rfind("/dev/pts/",0)!=0 ||
      !getenv("ROS_AUTOMATIC_DISCOVERY_RANGE") ||
      std::string(getenv("ROS_AUTOMATIC_DISCOVERY_RANGE"))!="LOCALHOST" ||
      getenv("ROS_DISCOVERY_SERVER") || getenv("ROS_STATIC_PEERS") ||
      !std::regex_match(argv[1],std::regex("/probe_[a-f0-9]{20}"))) return 2;
  const int fd=std::stoi(argv[4]);
  int type=0,family=0;
  socklen_t len=sizeof(type);
  if (fd<=2 || getsockopt(fd,SOL_SOCKET,SO_TYPE,&type,&len) || type!=SOCK_SEQPACKET ||
      getsockopt(fd,SOL_SOCKET,SO_DOMAIN,&family,&len) || family!=AF_UNIX) return 2;
  LegPlan plan{parse(argv[2]),parse(argv[3]),"synthetic",1.2};
  rclcpp::init(0,nullptr);
  std::string ns=argv[1];
  std::vector<std::string> args{"--ros-args"};
  for (std::string s:{"imu","joint_states","battery_state","moveit/imu_corrected","scan",
                      "odom","navigate_to_pose/_action/status","cmd_vel"}) {
    args.insert(args.end(),{"-r","/"+s+":="+ns+"/"+(s=="cmd_vel"?"virtual_twist":s)});
  }
  auto node=std::make_shared<rclcpp::Node>("pump_pty",ns,rclcpp::NodeOptions().arguments(args));
  auto odom_node=std::make_shared<rclcpp::Node>("pump_odom",ns,rclcpp::NodeOptions()
    .arguments({"--ros-args","-r","imu:=moveit/imu_corrected",
                "-r","/moveit/imu_corrected:="+ns+"/moveit/imu_corrected"})
    .parameter_overrides({rclcpp::Parameter("odometry.use_imu",true),
                         rclcpp::Parameter("odometry.frame_id","odom"),
                         rclcpp::Parameter("odometry.child_frame_id","base_footprint"),
                         rclcpp::Parameter("namespace",""),
                         rclcpp::Parameter("odometry.publish_tf",false)}));
  robotis::turtlebot3::Odometry odom(odom_node,.287,.033);
  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node);exec.add_node(odom_node);
  robotis::turtlebot3::DynamixelSDKWrapper sdk({path,200,1000000,2.f});
  sdk.init_read_memory(10,164);
  BoardPublishers pubs(*node);
  Local local{*node,plan,fd,ns};
  const auto until=local_time().mono+5000000000;
  while (node->count_publishers(ns+"/navigate_to_pose/_action/status")!=1 ||
         node->count_publishers(ns+"/moveit/imu_corrected")!=1 ||
         node->count_subscribers(ns+"/imu")<1 || node->count_subscribers(ns+"/joint_states")<2) {
    if (local_time().mono>until) throw std::runtime_error("discovery");
    exec.spin_once(std::chrono::milliseconds(10));
  }
  Binding binding{plan.goal_id,local.endpoint("virtual_twist"),{pubs.imu_id(),pubs.joints_id(),
      local.endpoint("moveit/imu_corrected"),local.endpoint("odom")},local.endpoint("scan"),
      local.endpoint("navigate_to_pose/_action/status")};
  bool ok=run_reserved(1,sdk,*node,exec,pubs,binding,plan,local,"BENCH");
  rclcpp::shutdown();
  return ok?0:3;
} catch(const std::exception & e) {
  std::cerr<<"bench exception: "<<e.what()<<std::endl;
  return 4;
}
