// Construct Jazzy message types in memory only. No ROS initialization.
#include "ros_input.hpp"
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
}  // namespace

int main() {
  commands();
  scans();
  feedback();
  std::cout << "Jazzy in-memory stamped velocity, scan and matched feedback checks passed.\n";
}
