// Construct Jazzy message types in memory only. No ROS initialization.
#include "driver_cycle.hpp"
#include "feedback_join.hpp"
#include "sdk_leg.hpp"
#include <atomic>
#include <iostream>

using namespace moveit_guard::continuous;
namespace input = moveit_guard::continuous::ros_input;
namespace {
constexpr int64_t stamp = 1234567890LL;
constexpr auto nan_value = std::numeric_limits<double>::quiet_NaN();
#define CHECK(expression) do { if (!(expression)) throw std::runtime_error(#expression); } while (0)

template<typename F>
void invalid(F f) {
  try { f(); }
  catch (const std::invalid_argument &) { return; }
  throw std::runtime_error("accepted malformed input");
}

std_msgs::msg::Header header(const char * frame) {
  std_msgs::msg::Header h;
  h.frame_id = frame;
  h.stamp.sec = 1;
  h.stamp.nanosec = 234567890;
  return h;
}

void revoked_lease() {
  BoardLease lease;
  std::array<uint8_t,174> registers{};
  registers[148] = 1;
  const auto byte = [&](int address) {return registers.at(address);};
  lease.check(byte, std::nullopt, false, {});
  CHECK(!lease.expired());
  registers[19] = 42;
  registers[15] = 1;
  lease.check(byte, 42, false, {1,1});
  // Stopping observations and a healthy echo cannot substitute for expiry.
  for (int i=0; i<60; ++i) lease.check(byte, 42, true, {});
  CHECK(!lease.expired());
  registers[15] = 0;
  invalid([&]{lease.check(byte, 42, false, {});});
  invalid([&]{lease.check(byte, 42, true, {0,1});});
  invalid([&]{lease.check(byte, 41, true, {});});
  for (int i=150; i<174; ++i) {
    registers[i] = 1;
    invalid([&]{lease.check(byte, 42, true, {});});
    registers[i] = 0;
  }
  CHECK(!lease.expired());
  lease.check(byte, 42, true, {});
  CHECK(lease.expired());
  lease.check(byte, 42, true, {});
  CHECK(lease.expired());
  registers[15] = 1;
  invalid([&]{lease.check(byte, 42, true, {});});
  invalid([&]{lease.check(byte, 42, false, {});});
}

void commands() {
  geometry_msgs::msg::TwistStamped t;
  t.header = header("base_link");
  t.twist.linear.x = .02;
  t.twist.angular.z = -.05;
  rmw_gid_t sender{};
  Goal goal{};
  goal[15] = 41;
  using Status = action_msgs::msg::GoalStatus;
  rmw_gid_t nav{};
  nav.data[0] = 2;
  input::GoalEvidence proof{goal, input::gid(nav), nav, action_msgs::msg::GoalStatusArray{}};
  Status current;
  current.goal_info.goal_id.uuid = goal;
  current.goal_info.stamp.sec = 1;
  current.status = Status::STATUS_EXECUTING;
  proof.status.status_list.push_back(current);
  invalid([&] { input::command(t, proof, sender); });
  sender.data[0] = 1;
  sender.data[sizeof(sender.data)-1] = 201;
  auto bad_proof = [&](auto fn) {
    auto copy = proof;
    fn(copy);
    invalid([&] { input::command(t, copy, sender); });
  };
  bad_proof([](auto & p) { p.reserved = {}; });
  bad_proof([](auto & p) { p.reserved[0]++; });
  bad_proof([](auto & p) { p.status_sender.data[0]++; });
  bad_proof([](auto & p) { p.status.status_list.clear(); });
  bad_proof([&](auto & p) { p.status.status_list.push_back(current); });
  bad_proof([&](auto & p) { p.status.status_list.front().goal_info.stamp = t.header.stamp; });
  for (const auto value : {Status::STATUS_CANCELING, Status::STATUS_ACCEPTED,
                           Status::STATUS_SUCCEEDED, Status::STATUS_UNKNOWN}) {
    bad_proof([&](auto & p) { p.status.status_list.front().status = value; });
  }
  auto other = current;
  other.goal_info.goal_id.uuid[0]++;
  bad_proof([&](auto & p) { p.status.status_list.push_back(other); });
  other.status = Status::STATUS_SUCCEEDED;
  proof.status.status_list.push_back(other);
  auto c = input::command(t, proof, sender);
  CHECK(c.navigator == input::gid(nav));
  CHECK(c.sender.size() == sizeof(sender.data));
  CHECK(c.sender.front() == 1 && c.sender[1] == 0 && uint8_t(c.sender.back()) == 201);
  CHECK(c.goal == goal && c.stamp == stamp && c.linear == .02 && c.angular == -.05);
  t.header.frame_id = "base_footprint";
  CHECK(input::command(t, proof, sender).goal == goal);
  auto corrupt = [&](auto fn) {
    auto m = t;
    fn(m);
    invalid([&] { input::command(m, proof, sender); });
  };
  corrupt([](auto & m) { m.twist.linear.z = .01; });
  corrupt([](auto & m) { m.twist.angular.x = nan_value; });
  corrupt([](auto & m) { m.twist.angular.z = nan_value; });
  corrupt([](auto & m) { m.header.frame_id = "map"; });
  corrupt([](auto & m) { m.header.stamp.sec = 0; });
  corrupt([](auto & m) { m.header.stamp.nanosec = 1000000000; });
  const auto expected = input::gid(sender);
  auto trailing = [&](int64_t previous=stamp-1, int64_t now=stamp) {
    return input::trailing_zero(t,proof,sender,expected,previous,now);
  };
  invalid([&] { trailing(); });  // motion after revoke
  t.twist = geometry_msgs::msg::Twist();
  CHECK(trailing()==stamp);
  proof.status.status_list.front().status = Status::STATUS_SUCCEEDED;
  CHECK(trailing()==stamp);
  invalid([&] { trailing(stamp); });
  invalid([&] { trailing(stamp-1,stamp+150000000); });
  invalid([&] { trailing(stamp-1,stamp-1); });
  t.twist.angular.z = nan_value;
  invalid([&] { trailing(); });
  t.twist = geometry_msgs::msg::Twist();
  sender.data[1]++;
  invalid([&] { trailing(); });
  sender.data[1]--;
  proof.status.status_list.front().goal_info.goal_id.uuid[0]++;
  invalid([&] { trailing(); });
}

void scans() {
  sensor_msgs::msg::LaserScan s;
  s.header = header("base_scan");
  s.range_min = .16f;
  s.range_max = 6.f;
  constexpr float pi = 3.141592653589793f;
  s.angle_min = -pi;
  s.angle_increment = pi/180;
  s.angle_max = pi;
  s.ranges.assign(360, 2.);
  CHECK(!input::scan(s, false).coverage_ok);
  CHECK(input::scan(s, true).coverage_ok);
  {
    auto ld08 = s;
    ld08.range_min = 0.f;
    ld08.range_max = 100.f;
    ld08.ranges.assign(360, 9.491f);
    ld08.ranges[0] = 8.f;
    CHECK(!input::scan(ld08, true).coverage_ok);
    ld08.ranges[1] = .157f;
    CHECK(input::scan(ld08, true).raw_near_hits == 1);
    ld08.ranges[1] = 2.f;
    CHECK(input::scan(ld08, true).coverage_ok);
  }
  {
    auto edge = s;
    edge.ranges[180-53] = .156f;
    edge.ranges[180-52] = .156f;
    edge.ranges[180-57] = .151f;
    edge.ranges[180-51] = .155f;
    edge.ranges[180-55] = .149f;
    const auto observed = input::scan(edge, false);
    CHECK(observed.raw_near_hits == 5 && observed.post_candidates == 3);
    CHECK(!observed.coverage_ok);
    auto field = s;
    // 12/29 observations. A 1 mm outer residual and a 17 mm offset
    // remain real hits even if both neighbours look like post returns.
    field.ranges[180+57] = .164f;
    field.ranges[180+58] = .162f;
    field.ranges[180+123] = .196f;
    field.ranges[180+124] = .213f;
    const auto diagnostic = input::scan(field, false);
    CHECK(diagnostic.raw_near_hits == 4 && diagnostic.post_candidates == 2);
    CHECK(diagnostic.post_boundary_hits == 1 && !diagnostic.coverage_ok);
    field.ranges[180+57] = .161f;  // closer is never an outer residual
    field.ranges[180+55] = .164f;  // outside the angular band
    const auto changed = input::scan(field, true);
    CHECK(changed.raw_near_hits == 5 && changed.post_candidates == 2);
    CHECK(changed.post_boundary_hits == 0);
  }
  s.ranges[0] = .001f;
  s.ranges[91] = .157f;
  s.ranges[92] = .157f;
  s.ranges[359] = .30f;
  s.ranges[35] = std::nextafter(.30f, 1.f);
  s.ranges[10] = 0.;
  s.ranges[12] = std::numeric_limits<float>::infinity();
  s.ranges[32] = std::numeric_limits<float>::quiet_NaN();
  auto result = input::scan(s, false);
  CHECK(result.raw_near_hits == 4 && !result.coverage_ok && result.stamp == stamp);
  CHECK(input::scan(s, true).raw_near_hits == 4 && s.ranges[359] == .30f);
  auto corrupt = [&](auto fn) {
    auto m = s;
    fn(m);
    invalid([&] { input::scan(m, true); });
  };
  corrupt([](auto & m) { m.header.frame_id = "map"; });
  corrupt([](auto & m) { m.angle_increment = 0; });
  corrupt([](auto & m) { m.angle_max = 3.; });
  corrupt([](auto & m) { m.ranges.push_back(1.); });
  corrupt([](auto & m) { m.range_min = -1.; });
  corrupt([](auto & m) { m.range_max = nan_value; });
  corrupt([](auto & m) { m.ranges.clear(); });
  corrupt([](auto & m) { m.scan_time = -1.; });
  corrupt([](auto & m) { m.intensities.push_back(2.); });
  s.angle_max -= s.angle_increment*.5f;
  CHECK(input::scan(s, true).raw_near_hits == 4);
  s.ranges.assign(360, 0.f);
  CHECK(!input::scan(s, true).coverage_ok);
  s.ranges.assign(180, 3.f);
  s.angle_max = 0;
  CHECK(!input::scan(s, true).coverage_ok);
}

struct Sensors {
  input::BoardRead board{41000, 451, stamp, {17, -18}, {0, 0}, true};
  sensor_msgs::msg::JointState joints;
  sensor_msgs::msg::Imu corrected;
  nav_msgs::msg::Odometry odom;
  Sensors() {
    joints.header = header("base_link");
    joints.name = {"wheel_right_joint", "wheel_left_joint"};
    joints.velocity = {0., 0.};
    joints.position = {1., 2.};
    corrected.header = header("imu_link");
    corrected.orientation.w = 1.;
    odom.header = header("odom");
    odom.child_frame_id = "base_footprint";
    odom.pose.pose.orientation.z = std::sin(-.3);
    odom.pose.pose.orientation.w = std::cos(-.3);
    odom.pose.pose.position.x = -.12;
    odom.pose.pose.position.y = .15;
  }
  Sample get() const { return input::sample(joints, corrected, odom, board); }
};

void feedback() {
  Sensors s;
  Sample v = s.get();
  CHECK(v.board_ms == 451 && v.read_at == 41000 && v.ticks == s.board.ticks && v.velocity == s.board.velocity);
  CHECK(v.wheel_stamp == stamp && v.imu_stamp == stamp && v.odom_stamp == stamp);
  CHECK(v.x == -.12 && v.y == .15 && std::abs(v.yaw+.6) < 1.e-12);
  s.board.velocity[0] = 1;
  invalid([&] { s.get(); });
  s.joints.velocity[1] = .229 * .0034557519189487725;
  CHECK(s.get().velocity == s.board.velocity);
  auto corrupt = [&](auto fn) {
    auto copy = s;
    fn(copy);
    invalid([&] { copy.get(); });
  };
  corrupt([](auto & m) { m.board.successful = false; });
  corrupt([](auto & m) { m.board.stamp--; });
  corrupt([](auto & m) { m.board.read_at = 0; });
  corrupt([](auto & m) { m.joints.name[1] = m.joints.name[0]; });
  corrupt([](auto & m) { m.joints.velocity.clear(); });
  corrupt([](auto & m) { m.joints.velocity[1] *= -1; });
  corrupt([](auto & m) { m.joints.velocity[1] *= 2; });
  corrupt([](auto & m) { m.joints.position[0] = nan_value; });
  corrupt([](auto & m) { m.corrected.header.stamp.nanosec++; });
  corrupt([](auto & m) { m.corrected.orientation_covariance[0] = -1.; });
  corrupt([](auto & m) { m.corrected.angular_velocity.z = nan_value; });
  corrupt([](auto & m) { m.odom.header.stamp.nanosec++; });
  corrupt([](auto & m) { m.odom.child_frame_id = "base_link"; });
  corrupt([](auto & m) { m.odom.pose.pose.orientation.w = 0.; });
  corrupt([](auto & m) { m.odom.twist.covariance[35] = -1.; });
  corrupt([](auto & m) { m.odom.pose.covariance[1] = nan_value; });
  corrupt([](auto & m) { m.odom.twist.twist.linear.x = nan_value; });
}

struct RegisterImage {
  std::array<int32_t, 174> data{};
  std::atomic<bool> guard_fault{false};
  bool mixed = false;
  RegisterImage() {
    data[10] = 123;
    data[42] = 1120;
    data[149] = 1;
    data[136] = -42;
    data[140] = 17;
  }
  template<class T> T get_data_from_device(uint16_t address, uint16_t width) {
    CHECK(width == sizeof(T));
    if (mixed && address == 140) ++data[10];
    return data.at(address);
  }
};

void opencr() {
  RegisterImage image;
  input::OpenCRFrame frame(image, 9300, stamp);
  Input in;
  Sensors s;
  frame.match(in, s.joints, s.corrected, s.odom);
  CHECK(in.board_ok && in.torque_on && in.buttons_clear && in.voltage_cv == 1120);
  CHECK(in.sample->ticks[0] == -42 && in.sample->ticks[1] == 17);
  CHECK(!in.telemetry_ok && !in.interlocks_ok && !in.active && !in.manual);
  s.odom.header.stamp.nanosec++;
  invalid([&]{frame.match(in, s.joints, s.corrected, s.odom);});
  CHECK(!in.sample && !in.board_ok);
  for (int address : {18, 26, 27, 59, 149, 42}) {
    RegisterImage bad;
    bad.data[address] = address == 42 ? 1119 : address == 149 ? 0 : 1;
    invalid([&]{input::OpenCRFrame(bad, 9300, stamp);});
  }
  RegisterImage held;
  held.data[26]=1;
  held.data[WheelStatus::phase_addr]=WheelStatus::reviewing;
  // A three-argument read (including preflight) never accepts a button.
  invalid([&]{input::OpenCRFrame(held,9300,stamp);});
  auto capture=[&]{return input::OpenCRFrame(held,9300,stamp,true);};
#ifdef MOVEIT_BUTTON_TRIAL
  CHECK(capture().status().phase==WheelStatus::reviewing);
#else
  invalid(capture);
#endif
  auto corrupt=[&](int address, int value) {
    const auto saved=held.data.at(address);
    held.data.at(address)=value;
    invalid(capture);
    held.data.at(address)=saved;
  };
  corrupt(26,0);
  corrupt(26,2);
  corrupt(27,1);
  corrupt(27,2);
  corrupt(128,1);
  corrupt(132,-1);
  corrupt(WheelStatus::event_addr,1);
  for (int address=150; address<174; ++address) corrupt(address,1);
  for (auto phase : {WheelStatus::locked,WheelStatus::approved,WheelStatus::ready,
                     WheelStatus::commanded,WheelStatus::inhibited,WheelStatus::stopping})
    corrupt(WheelStatus::phase_addr,phase);
  image.mixed = true;
  invalid([&]{input::OpenCRFrame(image, 9300, stamp);});
  image.mixed = false;
  image.guard_fault = true;
  invalid([&]{input::OpenCRFrame(image, 9300, stamp);});
}

rmw_gid_t sender(uint8_t index) {
  rmw_gid_t id{};
  id.data[sizeof(id.data)-1] = index;
  return id;
}

const Binding bound{Goal{1}, Gid(16,'v'),
  {input::gid(sender(1)), input::gid(sender(2)), input::gid(sender(3)), input::gid(sender(4))},
  Gid(16,'l'), Gid(16,'n')};
constexpr int64_t start = 41000, period = 50000000;

struct Reading : Sensors {
  RegisterImage image;
  sensor_msgs::msg::Imu raw;
  int64_t delta;
  explicit Reading(int n) : delta(n * period) {
    image.data[10] += 50*n;
    joints.header.stamp.nanosec += delta;
    odom.header.stamp = corrected.header.stamp = joints.header.stamp;
    raw = corrected;
    raw.angular_velocity.z = .004;  // suppressed by yaw correction at rest
    corrected.orientation.z = std::sin(-.3);
    corrected.orientation.w = std::cos(-.3);
  }
  void capture(input::FeedbackJoin & q) {
    q.capture(input::OpenCRFrame(image, start+delta, stamp+delta));
  }
  void deliver(input::FeedbackJoin & q) {
    q.odometry(odom, sender(4));
    q.joints(joints, sender(2));
    q.raw(raw, sender(1));
    q.corrected(corrected, sender(3));
  }
};

void joined_reads() {
  Input in;
  in.sources = bound;
  in.unique_sensors = true;
  input::FeedbackJoin q(bound.sensors);
  Reading a(0), b(1);
  a.capture(q);
  b.capture(q);
  q.joints(a.joints, sender(2));
  q.joints(b.joints, sender(2));
  a.joints.velocity[0] = 3.;  // already captured by value
  q.raw(a.raw, sender(1));
  q.odometry(a.odom, sender(4));
  CHECK(!q.take(start+period, in) && !in.telemetry_ok);
  q.corrected(a.corrected, sender(3));
  CHECK(q.take(start+period, in) && in.sample->wheel_stamp == stamp);
  CHECK(!in.active && !in.manual && !in.command && !in.interlocks_ok);
  CHECK(!q.take(start+period, in) && !in.sample && !in.board_ok);
  q.corrected(b.corrected, sender(3));
  q.odometry(b.odom, sender(4));
  q.raw(b.raw, sender(1));
  CHECK(q.take(start+period, in) && in.sample->wheel_stamp == stamp+period);
  CHECK(!q.take(start+period, in) && !in.sample && !in.voltage_cv);

  const auto reject = [&](auto corrupt) {
    input::FeedbackJoin stream(bound.sensors);
    Reading first(0);
    first.capture(stream);
    auto frame = in;
    invalid([&]{corrupt(stream, first, frame);});
    invalid([&]{stream.take(start, in);});  // restoring good input cannot clear a fault
    CHECK(!in.telemetry_ok && !in.sample);
  };
  reject([](auto & s, auto & m, auto &){m.capture(s);});
  reject([](auto & s, auto & m, auto &){s.raw(m.raw, sender(3));});
  reject([](auto & s, auto & m, auto &){m.deliver(s); s.joints(m.joints, sender(2));});
  reject([&](auto & s, auto &, auto &){b.capture(s); b.deliver(s);});  // skipped one
  reject([](auto & s, auto &, auto &){for (int i=1; i<=4; ++i) Reading(i).capture(s);});
  reject([](auto & s, auto &, auto & f){s.take(start+180000000, f);});
  reject([](auto & s, auto &, auto & f){f.sources.sensors[0] = "gone"; s.take(start, f);});
  reject([](auto & s, auto & m, auto & f){
    m.raw.orientation.w = 0; m.deliver(s); s.take(start, f);
  });
  reject([](auto & s, auto & m, auto & f){
    m.corrected.angular_velocity.x = .01; m.deliver(s); s.take(start, f);
  });
  reject([](auto & s, auto & m, auto & f){
    m.raw.orientation.x = std::sin(.1); m.raw.orientation.w = std::cos(.1);
    m.deliver(s); s.take(start, f);
  });
  auto same = bound.sensors;
  same[2] = same[0];
  invalid([&]{input::FeedbackJoin invalid_pair(same);});
}

struct ZeroOnly {
  std::atomic<bool> guard_fault{false};
  unsigned zeros = 0;
  template<class Select> bool write_guarded(Select select) {
    uint8_t bytes[24]{};
    select(bytes);
    for (auto byte : bytes) CHECK(!byte);
    ++zeros;
    return true;
  }
};

void stopped_join() {
  input::FeedbackJoin q(bound.sensors);
  ZeroOnly memory;
  DriverCycle driver(bound, LegPlan{bound.goal, Goal{2}, "fixture", 1.2});
  driver.revoke();  // never armed
  for (int n=0; n<5; ++n) {
    Reading r(n);
    r.capture(q);
    r.deliver(q);
    const moveit_guard::Time now{start+r.delta+5000000, stamp+r.delta+5000000};
    Input in;
    in.sources = bound;
    in.unique_sensors = true;
    CHECK(q.take(now.mono, in));
    in.publishers = 1;
    in.watchdog_ok = in.interlocks_ok = in.localized = in.clearance_ok = true;
    in.scan = Scan{stamp+r.delta, true, 0};
    CHECK(!driver.poll(memory, [&]{return in;}, [&]{return now;}));
    const auto report = driver.stop_report(now);
    CHECK(report.last_read_at == start+r.delta);
    CHECK(report.state == (n == 4 ? StopState::confirmed : StopState::pending));
  }
  CHECK(memory.zeros == 5 && !memory.guard_fault);
}
}  // namespace

int main() {
  revoked_lease();
  commands();
  scans();
  feedback();
  opencr();
  joined_reads();
  stopped_join();
  std::cout << "Jazzy in-memory stamped velocity, scan and matched feedback checks passed.\n";
}
