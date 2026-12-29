// #69 stationary audit. No writes, heartbeat, approval or velocity input.
#include "board_pump.hpp"
#include "turtlebot3_node/dynamixel_sdk_wrapper.hpp"
#include "turtlebot3_node/odometry.hpp"
#include <iostream>
#include <thread>

using namespace moveit_guard::continuous;

namespace {
// Monotonic host durations, not board-clock timestamps. Retain the phases
// straddling the largest board gap, so independent peaks are not added.
struct Phases {
  int64_t read=0, check=0, publish=0, spin=0;
  void update(const Phases & p) {
    read=std::max(read,p.read);
    check=std::max(check,p.check);
    publish=std::max(publish,p.publish);
    spin=std::max(spin,p.spin);
  }
};
}
int main(int argc, char **argv) try {
  if (argc!=2 || !getenv("ROS_AUTOMATIC_DISCOVERY_RANGE") ||
      std::string(getenv("ROS_AUTOMATIC_DISCOVERY_RANGE"))!="LOCALHOST" ||
      getenv("ROS_DISCOVERY_SERVER") || getenv("ROS_STATIC_PEERS")) return 2;
  const std::string port=argv[1];
  if (port!="/dev/ttyACM0" && port.rfind("/dev/pts/",0)!=0) return 2;
  rclcpp::init(0,nullptr);
  auto node=std::make_shared<rclcpp::Node>("stationary_board");
  auto odom_node=std::make_shared<rclcpp::Node>("stationary_odom",rclcpp::NodeOptions()
    .arguments({"--ros-args","-r","imu:=moveit/imu_corrected"})
    .parameter_overrides({rclcpp::Parameter("odometry.use_imu",true),
                         rclcpp::Parameter("odometry.frame_id","odom"),
                         rclcpp::Parameter("odometry.child_frame_id","base_footprint"),
                         rclcpp::Parameter("namespace",""),
                         rclcpp::Parameter("odometry.publish_tf",false)}));
  robotis::turtlebot3::Odometry odom(odom_node,.287,.033);
  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node);
  exec.add_node(odom_node);
  BoardPublishers pubs(*node);
  robotis::turtlebot3::DynamixelSDKWrapper sdk({port,200,1000000,2.f});
  sdk.init_read_memory(10,164);
  const auto byte=[&](int a){return sdk.get_data_from_device<uint8_t>(a,1);};
  uint32_t last=0, peak=0;
  std::array<int32_t,2> lo{},hi{};
  unsigned count=0;
  Phases previous, maxima, gap_previous;
  int64_t gap_read=0, last_start=0, peak_period=0;
  const auto end=local_time().mono+26000000000LL;
  while (rclcpp::ok() && local_time().mono<end) {
    const auto t=local_time();
    if (count) peak_period=std::max(peak_period,t.mono-last_start);
    last_start=t.mono;
    sdk.read_data_set();
    const auto read_end=local_time().mono;
    const ros_input::OpenCRFrame frame(sdk,t.mono,t.wall);
    const auto &b=frame.board();
    // Measure total encoder span, never forgive accumulating creep.
    if (!count) lo=hi=b.ticks;
    for (int i=0;i<2;++i) {
      lo[i]=std::min(lo[i],b.ticks[i]);
      hi[i]=std::max(hi[i],b.ticks[i]);
      if (int64_t(hi[i])-lo[i]>2) throw std::runtime_error("encoder excursion");
    }
    if (byte(14) || byte(15) || byte(148)!=1 || b.velocity[0] || b.velocity[1] ||
        (count && b.board_ms<=last) || node->count_publishers("/cmd_vel") ||
        node->count_publishers("/clock")) throw std::runtime_error("stationary precondition");
    for (int i=150;i<174;++i) if (byte(i)) throw std::runtime_error("residual command");
    if (count && b.board_ms-last>peak) {
      peak=b.board_ms-last;
      gap_previous=previous;
      gap_read=read_end-t.mono;
    }
    last=b.board_ms;
    ++count;
    const auto check_end=local_time().mono;
    pubs.publish(sdk,b);
    const auto publish_end=local_time().mono;
    while (rclcpp::ok() && local_time().mono-t.mono<33000000)
      exec.spin_once(std::chrono::milliseconds(2));
    previous={read_end-t.mono,check_end-read_end,publish_end-check_end,
              local_time().mono-publish_end};
    maxima.update(previous);
  }
  const auto final_period=local_time().mono-last_start;
  const bool complete=rclcpp::ok() && local_time().mono>=end && count>=2;
  std::cout<<"peak_period_us="<<peak_period/1000
           <<" read_us="<<maxima.read/1000<<" check_us="<<maxima.check/1000
           <<" publish_us="<<maxima.publish/1000<<" spin_window_us="<<maxima.spin/1000
           <<" gap_prev_read_us="<<gap_previous.read/1000
           <<" gap_prev_check_us="<<gap_previous.check/1000
           <<" gap_prev_publish_us="<<gap_previous.publish/1000
           <<" gap_prev_spin_window_us="<<gap_previous.spin/1000
           <<" gap_next_read_us="<<gap_read/1000<<" complete="<<complete<<"\n";
  std::cout<<"stationary_reads="<<count<<" peak_board_ms="<<peak
           <<" encoder_span="<<hi[0]-lo[0]<<","<<hi[1]-lo[1]<<" authorized=false\n";
  if (rclcpp::ok()) rclcpp::shutdown();
  return !complete || peak>=100 || peak_period>=100000000 ||
         maxima.read>=100000000 || final_period>=100000000;
} catch (const std::exception &e) {
  std::cerr<<e.what()<<std::endl;
  return 3;
}
