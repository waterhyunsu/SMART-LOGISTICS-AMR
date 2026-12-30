// PTY-only, no hardware fallback. Simulated downstream sources and supervisor.
#include "board_pump.hpp"
#include "turtlebot3_node/dynamixel_sdk_wrapper.hpp"
#include <unistd.h>
#include <iostream>
using namespace moveit_guard::continuous;
struct Fixture {
  using Status=action_msgs::msg::GoalStatusArray;
  using Cmd=geometry_msgs::msg::TwistStamped;
  using Imu=sensor_msgs::msg::Imu;
  using Odom=nav_msgs::msg::Odometry;
  using Laser=sensor_msgs::msg::LaserScan;
  rclcpp::Node & n;
  std::string test;
  rclcpp::TimerBase::SharedPtr delay{};
  rclcpp::Publisher<Status>::SharedPtr status=n.create_publisher<Status>("/navigate_to_pose/_action/status",rclcpp::QoS(10).transient_local());
  rclcpp::Publisher<Cmd>::SharedPtr cmd=n.create_publisher<Cmd>("/cmd_vel",5);
  rclcpp::Publisher<Imu>::SharedPtr corrected=n.create_publisher<Imu>("/moveit/imu_corrected",5);
  rclcpp::Publisher<Odom>::SharedPtr odom=n.create_publisher<Odom>("/odom",5);
  rclcpp::Publisher<Laser>::SharedPtr laser=n.create_publisher<Laser>("/scan",5);
  void prepare(rclcpp::executors::SingleThreadedExecutor & exec) {
    const auto start=local_time();
    while (!status->get_subscription_count() || !cmd->get_subscription_count() ||
           !laser->get_subscription_count() || !odom->get_subscription_count() ||
           !corrected->get_subscription_count()) {
      if (local_time().mono-start.mono>2000000000) throw std::runtime_error("no discovery");
      exec.spin_once(std::chrono::milliseconds(5));
    }
    Status s;
    action_msgs::msg::GoalStatus e;
    e.goal_info.goal_id.uuid=Goal{1};
    e.goal_info.stamp=rclcpp::Time(start.wall-1000000000);
    e.status=e.STATUS_EXECUTING;
    s.status_list.push_back(e);
    status->publish(s);
    const auto until=std::chrono::steady_clock::now()+std::chrono::milliseconds(200);
    while (std::chrono::steady_clock::now()<until) exec.spin_once(std::chrono::milliseconds(5));
    std::cerr<<link_hex(ros_input::gid(status->get_gid()))<<std::endl;
  }
  void observe(const ros_input::BoardRead & b,uint64_t seq,bool stopping) {
    Imu i;
    i.header.stamp=rclcpp::Time(b.stamp);
    i.header.frame_id="imu_link";i.orientation.w=1;
    i.linear_acceleration.z=9.81f;
    if (seq==8 && test=="delayed") {
      delay=n.create_wall_timer(std::chrono::milliseconds(6),[this,i] {
        delay->cancel();
        corrected->publish(i);
      });
    } else if (seq!=11 || test!="missing") corrected->publish(i);
    Odom o;
    o.header.stamp=i.header.stamp;
    o.header.frame_id="odom";o.child_frame_id="base_footprint";
    o.pose.pose.orientation.w=1;
    o.pose.pose.position.x=(double(b.ticks[0])+b.ticks[1])*.033*std::acos(-1.)/4096.;
    odom->publish(o);
    Laser l;
    l.header.stamp=i.header.stamp;l.header.frame_id="base_scan";
    l.angle_increment=2*std::acos(-1.)/360;l.angle_max=359*l.angle_increment;
    l.range_min=.16;l.range_max=6;l.ranges.assign(360,2.f);
    if (seq==11 && test=="post") l.ranges[305]=.155f;
    if (seq!=11 || test!="missing-scan") laser->publish(l);
    if (!stopping && (seq!=11 || test!="missing-twist")) {
      Cmd v;
      v.header.stamp=i.header.stamp;v.header.frame_id="base_link";
      v.twist.linear.x=seq>=8?.03:0;
      cmd->publish(v);
    }
  }
  FieldEvidence evidence(const ros_input::BoardRead & b,uint64_t seq,bool stopping) {
    FieldEvidence e;
    e.view={Goal{1},Goal{2},b.read_at,!(test=="blind" && seq==11)};
    e.active=!stopping;e.localized=e.interlocks=e.watchdog=true;
    if (seq==6 && !stopping) e.grant=Approval{Goal{1},b.read_at,Goal{2}};
    return e;
  }
};

int main(int argc,char ** argv) {
  const char * path=ttyname(0);
  if (argc!=2 || !path || std::string(path).rfind("/dev/pts/",0)!=0 ||
      !getenv("ROS_AUTOMATIC_DISCOVERY_RANGE") ||
      std::string(getenv("ROS_AUTOMATIC_DISCOVERY_RANGE"))!="OFF") return 2;
  rclcpp::init(0,nullptr);
  auto node=std::make_shared<rclcpp::Node>("moveit_virtual_board");
  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node);
  robotis::turtlebot3::DynamixelSDKWrapper sdk({path,200,1000000,2.f});
  sdk.init_read_memory(10,164);
  BoardPublishers pubs(*node);
  Fixture fixture{*node,argv[1]};
  auto id=[](auto p){return ros_input::gid(p->get_gid());};
  Binding bind{Goal{1},id(fixture.cmd),{pubs.imu_id(),pubs.joints_id(),
      id(fixture.corrected),id(fixture.odom)},id(fixture.laser),id(fixture.status)};
  LegPlan plan{Goal{1},Goal{2},"synthetic",1.2};
  const bool ok=run_reserved(1,sdk,*node,exec,pubs,bind,plan,fixture,"BENCH");
  rclcpp::shutdown();
  return ok?0:3;
}
