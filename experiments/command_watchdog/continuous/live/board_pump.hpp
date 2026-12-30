#pragma once
#include "nav_owner.hpp"

namespace moveit_guard::continuous {
// The SDK cache belongs to the same single reader as serve_sdk_leg. Never
// issue a second serial read to make a missing group look complete.
class BoardPublishers {
  using Imu=sensor_msgs::msg::Imu;
  using Joint=sensor_msgs::msg::JointState;
  using Battery=sensor_msgs::msg::BatteryState;
  rclcpp::Publisher<Imu>::SharedPtr imu_;
  rclcpp::Publisher<Joint>::SharedPtr joints_;
  rclcpp::Publisher<Battery>::SharedPtr battery_;
  int64_t last_=0;
public:
  explicit BoardPublishers(rclcpp::Node & node)
    :imu_(node.create_publisher<Imu>("/imu",5)),
     joints_(node.create_publisher<Joint>("/joint_states",5)),
     battery_(node.create_publisher<Battery>("/battery_state",5)) {}
  Gid imu_id() const {return ros_input::gid(imu_->get_gid());}
  Gid joints_id() const {return ros_input::gid(joints_->get_gid());}
  template<class SDK>
  void publish(SDK & sdk,const ros_input::BoardRead & b) {
    if (!b.successful || b.stamp<=last_ || sdk.guard_fault.load())
      throw std::invalid_argument("invalid board publication");
    last_=b.stamp;
    const auto value=[&](int addr){return sdk.template get_data_from_device<float>(addr,4);};
    const rclcpp::Time stamp(b.stamp);
    Imu imu;
    imu.header.stamp=stamp;
    imu.header.frame_id="imu_link";
    auto & q=imu.orientation;
    q.w=value(96);q.x=value(100);q.y=value(104);q.z=value(108);
    auto & a=imu.linear_acceleration;
    a.x=value(72);a.y=value(76);a.z=value(80);
    auto & w=imu.angular_velocity;
    w.x=value(60);w.y=value(64);w.z=value(68);
    ros_input::detail::require_imu(imu);
    Joint wheels;
    wheels.header.stamp=stamp;
    wheels.header.frame_id="base_link";
    wheels.name={"wheel_left_joint","wheel_right_joint"};
    for (size_t i=0;i<2;++i) {
      wheels.position.push_back(b.ticks[i]*2.*std::acos(-1.)/4096.);
      wheels.velocity.push_back(b.velocity[i]*(.229*.0034557519189487725));
    }
    Battery battery;
    battery.header.stamp=stamp;
    battery.voltage=sdk.template get_data_from_device<int32_t>(42,4)*.01f;
    if (sdk.template get_data_from_device<uint32_t>(10,4)!=b.board_ms ||
        sdk.guard_fault.load() || !(battery.voltage>=11.2f && battery.voltage<=13.f))
      throw std::invalid_argument("mixed register image");
    battery.present=true;
    battery_->publish(battery);
    joints_->publish(wheels);
    imu_->publish(imu);
  }
};

// Corrected IMU, odometry and scan must arrive independently. The local
// supervisor supplies an expiring observation, not an automatic grant.
template<class SDK, class Supervisor>
bool run_with_intake(int fd, SDK & sdk, rclcpp::Node & node,
                  rclcpp::executors::SingleThreadedExecutor & exec,
                  BoardPublishers & pubs, const Binding & binding,
                  const LegPlan & plan, Supervisor & supervisor, const std::string & mode,
                  Intake & intake,FieldCheck verify = {},
                   std::function<void(const Goal &)> on_ready = {}) {
  if (binding.sensors[0]!=pubs.imu_id() || binding.sensors[1]!=pubs.joints_id())
    throw std::invalid_argument("unbound sensor owner");

  NavOwner owner(node,binding,[&](const auto & read,uint64_t seq,bool stopping){
    pubs.publish(sdk,read);
    supervisor.observe(read,seq,stopping);
    // PTY fixtures emit one scan and (unless stopping) one twist per read.
    // Their callbacks may arrive after the synchronized odometry. Field
    // lidar and Nav2 have independent timestamps and keep their own checks.
    for (;;) {
      exec.spin_some(std::chrono::milliseconds(2));
      if (!rclcpp::ok() || intake.failed() || intake.blocked() ||
          local_time().mono-read.read_at>=50000000)
        throw std::invalid_argument("incomplete or obstructed cycle");
      if (intake.ready(read.stamp) &&
          (mode!="BENCH" || (intake.scan_at(read.stamp) &&
                            (stopping || owner.velocity_at(read.stamp))))) break;
      // spin_some drains already ready work without sleeping. Give the IMU
      // and odometry producers CPU until another callback arrives, then drain
      // again before accepting a frame. The original read deadline still applies.
      exec.spin_once(std::chrono::milliseconds(1));
    }
    return supervisor.evidence(read,seq,stopping);
  });
  supervisor.prepare(exec);
  return serve_live_leg(fd,sdk,binding,plan,intake,owner,mode,std::move(verify),std::move(on_ready));
}

template<class SDK, class Supervisor>
bool run_reserved(int fd, SDK & sdk, rclcpp::Node & node,
                  rclcpp::executors::SingleThreadedExecutor & exec,
                  BoardPublishers & pubs, const Binding & binding,
                  const LegPlan & plan, Supervisor & supervisor, const std::string & mode) {
  Intake intake(node);
  return run_with_intake(fd,sdk,node,exec,pubs,binding,plan,supervisor,mode,intake);
}
} // namespace moveit_guard::continuous
