// One Linux process owns board reads, the staged SDK writer and odometry.
// With no inherited supervisor channels the only permitted path is inspection.
#include "peer_route.hpp"
#include <unique_identifier_msgs/msg/uuid.hpp>
#include "board_pump.hpp"
#include "turtlebot3_node/dynamixel_sdk_wrapper.hpp"
#include "turtlebot3_node/odometry.hpp"
#include <filesystem>
#include <fstream>
#include <iostream>
#include <sstream>
#include <sys/ioctl.h>
#include <sys/stat.h>
#include <sys/file.h>
#include <termios.h>

using namespace moveit_guard::continuous;
namespace {
using Driver=robotis::turtlebot3::DynamixelSDKWrapper;
using Executor=rclcpp::executors::SingleThreadedExecutor;
void check(bool ok,const char *why) {
  if (!ok) throw std::runtime_error(why);
}
void exclusive(const std::string & path) {
  struct stat port{};
  check(stat(path.c_str(),&port)==0 && S_ISCHR(port.st_mode),"board device");
  int owned=-1;
  for (const auto & entry:std::filesystem::directory_iterator("/proc/self/fd")) {
    const int fd=std::stoi(entry.path().filename().string());
    struct stat info{};
    if (!fstat(fd,&info) && S_ISCHR(info.st_mode) && info.st_rdev==port.st_rdev) {
      check(owned<0 && fd>2,"shared board descriptor");
      owned=fd;
    }
  }
  check(owned>=0 && !flock(owned,LOCK_EX|LOCK_NB) && !ioctl(owned,TIOCEXCL),"port not exclusive");
}
Gid endpoint(rclcpp::Node &node,const std::string &topic,const std::string &owner="") {
  const auto list=node.get_publishers_info_by_topic(
      node.get_node_topics_interface()->resolve_topic_name(topic));
  check(list.size()==1 && (owner.empty() || list.front().node_name()==owner),"publisher not unique or unexpected");
  const auto &id=list.front().endpoint_gid();
  return Gid(reinterpret_cast<const char*>(id.data()),id.size());
}
struct Parked {
  Driver &sdk;
  rclcpp::Node &node;
  Executor &exec;
  BoardPublishers &pubs;
  Intake &intake;
  PeerRoute *peer;
  bool f75, post_relay;
  int64_t stamp=0,start=0,read_completed=0;
  uint32_t last=0,peak=0;
  std::array<int32_t,2> lo{},hi{};
  int min_cv=1300;
  int64_t prev_sdk=0,prev_publish=0,spin_peak=0,peer_ns=0;
  static constexpr int64_t limit_ns=100000000;
  // Format only on a hold. The SDK duration is wall elapsed, including descheduling.
  [[noreturn]] void hold(const char *reason,int64_t at,int64_t sdk_ns=-1,
                         const ros_input::BoardRead *b=nullptr) const {
    std::ostringstream out;
    out<<"board interval: "<<reason<<" host_gap_us="<<(start ? (at-start)/1000 : -1)
       <<" sdk_us="<<(sdk_ns<0 ? -1 : sdk_ns/1000)
       <<" prev_sdk_us="<<prev_sdk/1000<<" prev_publish_us="<<prev_publish/1000
       <<" max_spin_us="<<spin_peak/1000<<" peer_us="<<peer_ns/1000;
    if (b) out<<" board_delta_ms="<<int64_t(b->board_ms)-last;
    throw std::runtime_error(out.str());
  }
  void check_host(int64_t at,int64_t wall) const {
    if (!stamp) return;
    if (at<=start || at-start>=limit_ns) hold("host_gap",at);
    if (wall<=stamp) hold("wall_clock",at);
  }
  void check_interval(const ros_input::BoardRead &b,int64_t sdk_ns=-1) const {
    check_host(b.read_at,b.stamp);
    if (b.board_ms<=last || b.board_ms-last>=100)
      hold(b.board_ms==last ? "board_repeat" :
           b.board_ms<last ? "board_regressed" : "board_gap",b.read_at,sdk_ns,&b);
  }
  void sample() {
    const auto t=local_time();
    // A late wakeup already invalidates the interval. Do not start another read.
    check_host(t.mono,t.wall);
    sdk.read_data_set();
    read_completed=local_time().mono;
    const auto sdk_ns=read_completed-t.mono;
    if (sdk_ns>=limit_ns || (stamp && read_completed-start>=limit_ns))
      hold("read_deadline",t.mono,sdk_ns);
    if (!sdk.guard_fault.load() && !sdk.get_data_from_device<uint8_t>(149,1)) {
      const auto status=BoardGrant::read(sdk);
      check(status.phase!=WheelStatus::inhibited || status.event,
            "torque off; independent stop input unavailable; authorized=false");
      throw std::runtime_error("torque off; authorized=false");
    }
    const ros_input::OpenCRFrame frame(sdk,t.mono,t.wall);
    const auto &b=frame.board();
    auto byte=[this](int a){return sdk.get_data_from_device<uint8_t>(a,1);};
#ifndef MOVEIT_FIELD_TEST_PTY
    constexpr uint8_t identity[]={0,0x50,2,0,0,0,5,200};
    for (int i=0;i<8;++i) check(byte(i)==identity[i],"unexpected OpenCR identity");
#endif
    check(!byte(18) && !byte(26) && !byte(27) && !byte(59) && byte(149)==1,"board interlock");
    check(!byte(14) && !byte(15) && byte(148)==1 && !b.velocity[0] && !b.velocity[1],
          "not idle or another heartbeat owner");
    for (int a=150;a<174;++a) check(!byte(a),"residual command");
    if (!stamp) lo=hi=b.ticks;
    else {
      check_interval(b,sdk_ns);
      peak=std::max(peak,b.board_ms-last);
    }
    last=b.board_ms;
    start=t.mono;
    stamp=t.wall;
    for (size_t i=0;i<2;++i) {
      lo[i]=std::min(lo[i],b.ticks[i]); hi[i]=std::max(hi[i],b.ticks[i]);
      check(int64_t(hi[i])-lo[i]<=2,"encoder excursion");
    }
    min_cv=std::min(min_cv,sdk.get_data_from_device<int32_t>(42,4));
    const auto before_publish=local_time().mono;
    pubs.publish(sdk,b);
    prev_publish=local_time().mono-before_publish;
    prev_sdk=sdk_ns;
    spin_peak=peer_ns=0;
  }
  void spin() {
    exec.spin_once(std::chrono::milliseconds(2));
    intake.audit();
    check(rclcpp::ok() && !intake.failed() && !node.count_publishers("/clock"),"sensor audit");
  }
  void await_reservation(bool inspect,int proof_fd) {
    bool initial_report=false;
    uint32_t reports=0, locked_reports=0, inhibited_reports=0;
    const auto until=local_time().mono+(inspect?26000000000LL:120000000000LL);
    while (local_time().mono<until) {
      if (peer) {
        const auto before_peer=local_time().mono;
        check(peer->ready(node),"lost pinned Nav2 endpoints");
        peer_ns=local_time().mono-before_peer;
      }
      sample();
      // Reuse the same read. A parked legacy board remains inspectable.
      const auto status=BoardGrant::read(sdk);
      const bool locked=BoardGrant::locked(status);
      const bool inhibited=status.phase==WheelStatus::inhibited && !status.event;
      if (inhibited) ++inhibited_reports;
      if (!inspect) check(!inhibited,"independent stop input unavailable");
      ++reports;
      if (locked) ++locked_reports;
      if (!inspect) check(locked,"missing board lock report");
      do {
        const auto before_spin=local_time().mono;
        spin();
        spin_peak=std::max(spin_peak,local_time().mono-before_spin);
        if (!inspect) {
          pollfd req{0,POLLIN,0};
          if (poll(&req,1,0)) {
            check(req.revents==POLLIN && !intake.blocked(),"lost supervisor or obstructed");
            if (!intake.feed.attached()) {
              check(packet(0)=="sensors","expected sensor receiver");
              intake.feed.attach(proof_fd,f75 ? &node : nullptr,post_relay);
            } else if (intake.parked(stamp)) {
              if (initial_report) return;
              check(packet(0)=="idle","expected stationary output request");
              // sample() verified all 24 command bytes and both velocities.
              const auto out="idle "+std::to_string(start);
              check(send(0,out.data(),out.size(),MSG_DONTWAIT|MSG_NOSIGNAL)==ssize_t(out.size()),
                    "lost idle reader");
              initial_report=true;
            }
          }
        } else if (!peer) check(!node.count_publishers("/cmd_vel"),"unexpected command publisher");
      } while (local_time().mono-start<33000000 ||
               local_time().mono-read_completed<board_update_ns);
    }
    check(inspect,"no reservation");
    if (peer) {
      check(peer->ready(node),"peer dropped");
      std::cout<<"MATCHED_SENSORS "<<link_hex(endpoint(node,"/scan"))<<" "
               <<link_hex(endpoint(node,"/odom"))<<" authorized=false\n";
    }
    std::cout<<"streams="<<intake.streams()<<" groups="<<intake.groups
             <<" scans="<<intake.scans<<" post_only="<<intake.post_only
             <<" other="<<intake.mixed_or_other
             <<" boundary_points="<<intake.post_boundary_points
             <<" unknown_points="<<intake.other_points
             <<" peak_ms="<<peak<<" min_cv="<<min_cv
             <<" lock_reports="<<locked_reports<<"/"<<reports
             <<" inhibited_reports="<<inhibited_reports
             <<" blocked="<<intake.blocked()<<" authorized=false\n";
    check(intake.streams()==6 && intake.groups && intake.scans,"incomplete inspection");
  }
};
struct Supervisor {
  Parked &p;
  FieldProof &proof;
  FieldEvidence current{};
  void prepare(Executor &) {}
  void observe(const ros_input::BoardRead &read,uint64_t seq,bool) {
    // Called immediately after publishing this read, before joining callbacks.
    p.read_completed=local_time().mono;
    // FeedbackJoin's initial read has no baseline. Preserve the preflight one.
    if (seq==1) p.check_interval(read);
  }
  FieldEvidence evidence(const ros_input::BoardRead &,uint64_t,bool) {
    return std::exchange(current,FieldEvidence{});
  }
  std::string verify(const std::string &op,uint64_t seq) {
    const auto entered=local_time().mono;
    auto value=proof.take(op,seq);
    if (op=="preflight" || op=="tick" || op=="stop") {
      pollfd pending{0,POLLIN,0};
      check(board_interval(p.read_completed,entered,[]{return local_time().mono;},[&] {
        if (poll(&pending,1,0)!=0) return false;
        p.exec.spin_once(std::chrono::milliseconds(1));
        return rclcpp::ok() && !p.intake.failed() && !p.intake.blocked() &&
               !p.sdk.guard_fault.load() && !p.node.count_publishers("/clock");
      }) && poll(&pending,1,0)==0,"interrupted board interval");
      check(value.view.current(local_time().mono),"expired field evidence");
    }
    if (op=="preflight") {
      p.sample();
      check(BoardGrant::locked(BoardGrant::read(p.sdk)),"board not locked in preflight");
      do {
        p.spin();
        check(!p.intake.blocked() && local_time().mono-entered<50000000,"preflight timeout");
      } while (!p.intake.parked(p.stamp));
      const auto now=local_time().mono;
      check(value.view.current(now),"expired preflight");
      return "pending "+std::to_string(seq)+" 0 "+std::to_string(p.start)+" "+std::to_string(now);
    }
    if (op=="tick" || op=="stop") {
      if (seq==1) {
        check(op=="tick" && local_time().mono-p.start<Parked::limit_ns,"stale stationary evidence");
        p.intake.activate(p.stamp);
      }
      current=value;
    }
    return {};
  }
};
}

int main(int argc,char **argv) try {
#if defined(MOVEIT_MOTOR_TIMER) && defined(MOVEIT_FIELD_INPUT_ACK) && !defined(MOVEIT_FIELD_TEST_PTY)
  if (argc==2 && std::string(argv[1])=="--build-info") {
    std::cout<<"field_owner MOVEIT_MOTOR_TIMER\n";
    return 0;
  }
#endif
  const bool peer_inspect=argc==4 && std::string(argv[1])=="--inspect-peer";
#if defined(MOVEIT_MOTOR_TIMER) && defined(MOVEIT_FIELD_INPUT_ACK) && !defined(MOVEIT_FIELD_TEST_PTY)
  const std::string mode=(argc==4 || argc==5) ? argv[1] : "";
  const bool onboard=mode=="--supervised-onboard-f75" || mode=="--supervised-onboard-f75-post";
  const bool post_relay=mode=="--supervised-f75-post" || mode=="--supervised-onboard-f75-post";
  const bool f75=onboard || post_relay || mode=="--supervised-f75";
#else
  constexpr bool f75=false, post_relay=false, onboard=false;
#endif
  const bool peer_live=f75 || ((argc==4 || argc==5) && std::string(argv[1])=="--supervised-peer");
  const bool stream=peer_inspect || (argc==2 && std::string(argv[1])=="--inspect-feed");
  const bool inspect=stream || (argc==2 && std::string(argv[1])=="--inspect");
#ifdef MOVEIT_FIELD_TEST_PTY
  check(inspect || (argc==2 && std::string(argv[1])=="--virtual-supervised"),"expected test mode");
#else
  check(inspect || peer_live || (argc==2 && std::string(argv[1])=="--supervised"),"expected one mode");
#endif
  std::optional<PostAudit> posts;
  if (const char *path=getenv("MOVEIT_INSPECT_PROFILE")) {
    check(inspect,"post profile requires inspection mode");
    check(std::filesystem::is_regular_file(path),"expected post profile file");
    std::ifstream input(path);
    posts.emplace(PostAudit{read_geometry(input)});
  }
  std::optional<PeerRoute> peer;
  if (peer_inspect || peer_live) peer.emplace(argv[2],argv[3],argc==5 ? field_uuid(argv[4]) : Goal{},onboard);
  int proof_fd=-1;
  if (!inspect) {
    require_parent(0);
    struct stat cmd{}, evidence{};
    check(!fstat(0,&cmd) && !fstat(1,&evidence) && cmd.st_ino!=evidence.st_ino,"shared control channels");
  }
  if (stream || !inspect) {
    require_parent(1);
    proof_fd=dup(1);
    check(proof_fd>2 && dup2(2,1)==1,"reserve proof channel");
  }
  check(getenv("ROS_AUTOMATIC_DISCOVERY_RANGE") &&
        std::string(getenv("ROS_AUTOMATIC_DISCOVERY_RANGE"))=="LOCALHOST" &&
        !getenv("ROS_DISCOVERY_SERVER") && (peer || !getenv("ROS_STATIC_PEERS")) &&
        !getenv("ROS_LOCALHOST_ONLY") && !getenv("ROS_NAMESPACE"),"local graph required");
  rclcpp::init(0,nullptr);
  rclcpp::NodeOptions topics;
#ifdef MOVEIT_FIELD_TEST_PTY
  topics.arguments({"--ros-args","-r","/cmd_vel:=/mock_owner_velocity",
                     "-r","/navigate_to_pose/_action/status:=/mock_owner_status"});
#endif
  auto node=std::make_shared<rclcpp::Node>("moveit_field_owner",topics);
  std::function<void(const Goal &)> on_ready;
#ifdef MOVEIT_FIELD_INPUT_ACK
  if (f75) {
    using UUID=unique_identifier_msgs::msg::UUID;
    auto ready=node->create_publisher<UUID>("/moveit/zero_ack_goal",rclcpp::QoS(1).reliable());
    on_ready=[ready](const Goal &goal) {
      UUID msg;
      msg.uuid=goal;
      ready->publish(msg);
    };
  }
#endif
  auto odom_node=std::make_shared<rclcpp::Node>("moveit_field_odom",rclcpp::NodeOptions()
    .arguments({"--ros-args","-r","imu:=moveit/imu_corrected"})
    .parameter_overrides({rclcpp::Parameter("odometry.use_imu",true),
      rclcpp::Parameter("odometry.frame_id","odom"),
      rclcpp::Parameter("odometry.child_frame_id","base_footprint"),
      // Peer bringup owns odom -> base_footprint. The isolated inspector and
      // existing local bringup retain their original TF ownership.
      rclcpp::Parameter("namespace",""),rclcpp::Parameter("odometry.publish_tf",peer.has_value())}));
  robotis::turtlebot3::Odometry odom(odom_node,.287,.033);
  Executor exec;
  exec.add_node(node); exec.add_node(odom_node);
  if (peer) {
    peer->watch(*node);
    const auto until=local_time().mono+8000000000LL;
    while (!peer->ready(*node)) {
      check(rclcpp::ok() && local_time().mono<until,"Nav2 discovery timeout");
      exec.spin_once(std::chrono::milliseconds(30));
    }
  }
  BoardPublishers pubs(*node);
  Intake intake(*node,true,posts ? &*posts : nullptr);
  if (stream) intake.feed.attach(proof_fd);
#ifdef MOVEIT_FIELD_TEST_PTY
  const char *path=getenv("MOVEIT_FIELD_PTY");
  check(path && std::string(path).rfind("/dev/pts/",0)==0,"test requires PTY");
  const std::string port(path);
  check(port.size()>9 && port.find_first_not_of("0123456789",9)==std::string::npos,"invalid PTY");
#else
  const std::string port="/dev/ttyACM0";
#endif
  Driver sdk({port,200,1000000,2.f});
  exclusive(port);
  sdk.init_read_memory(0,174);
  Parked parked{sdk,*node,exec,pubs,intake,peer ? &*peer : nullptr,f75,post_relay};
  parked.await_reservation(inspect,proof_fd);
  if (inspect) {
    if (posts) {
      std::cout<<"profile_matches="<<posts->matches<<" profile_remaining="<<posts->remaining
               <<" profile_masked_rays="<<posts->masked_rays
               <<" profile_unscored_scans="<<posts->unscored_scans<<" authorized=false\n";
    }
    rclcpp::shutdown();
    return 0;
  }
  const auto plan=reservation(0);
  Binding binding{plan.goal_id,endpoint(*node,"/cmd_vel","collision_monitor"),
      {pubs.imu_id(),pubs.joints_id(),endpoint(*node,"/moveit/imu_corrected"),
       endpoint(*node,"/odom")},endpoint(*node,"/scan"),
       endpoint(*node,"/navigate_to_pose/_action/status","bt_navigator")};
  if (peer) peer->handoff(binding);
  FieldProof proof(proof_fd,plan,f75,onboard);
  Supervisor local{parked,proof};
  const bool ok=run_with_intake(0,sdk,*node,exec,pubs,binding,plan,local,"REAL",intake,
    [&](const std::string &op,uint64_t seq){return local.verify(op,seq);},std::move(on_ready));
  rclcpp::shutdown();
  return ok?0:3;
} catch (const std::exception &e) {
  std::cerr<<"field owner held: "<<e.what()<<std::endl;
  return 4;
}
