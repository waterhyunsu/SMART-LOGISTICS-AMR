// Conversion only. No ROS graph, hardware access, approval or velocity output.
// The caller must latch a stop on every invalid input, not silently skip it.
#pragma once

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

#include <action_msgs/msg/goal_status_array.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rmw/types.h>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>

#include "session.hpp"
#include "board_grant.hpp"

namespace moveit_guard::continuous::ros_input {

inline Gid gid(const rmw_gid_t & sender) {
  const Gid bytes(reinterpret_cast<const char *>(sender.data), sizeof(sender.data));
  if (bytes.find_first_not_of(char(0)) == Gid::npos)
    throw std::invalid_argument("unidentified publisher");
  return bytes;
}

namespace detail {
inline int64_t stamp(const std_msgs::msg::Header & h) {
  if (h.stamp.sec <= 0 || h.stamp.nanosec >= 1000000000u)
    throw std::invalid_argument("invalid source time");
  return int64_t{h.stamp.sec} * 1000000000LL + h.stamp.nanosec;
}

template<class Vector>
bool finite3(const Vector & v) {
  return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

inline bool unit(const geometry_msgs::msg::Quaternion & q) {
  return std::abs(std::hypot(std::hypot(q.x, q.y), std::hypot(q.z, q.w)) - 1.) <= .002;
}

template<size_t N>
bool covariance(const std::array<double, N> & c) {
  static_assert(N == 9 || N == 36);
  constexpr size_t stride = N == 9 ? 4 : 7;
  for (size_t i = 0; i < N; ++i)
    if (!std::isfinite(c[i]) || (i % stride == 0 && c[i] < 0)) return false;
  return true;
}

inline void require_imu(const sensor_msgs::msg::Imu & m) {
  if (m.header.frame_id != "imu_link" || !unit(m.orientation) ||
      !finite3(m.angular_velocity) || !finite3(m.linear_acceleration) ||
      !covariance(m.orientation_covariance) || !covariance(m.angular_velocity_covariance) ||
      !covariance(m.linear_acceleration_covariance))
    throw std::invalid_argument("invalid IMU");
}
}  // namespace detail

// TwistStamped has no action ID. Cross-check the reservation against the
// navigator's latest status, independently of the velocity publisher. Status
// is event-driven, not a heartbeat: the owner's live lease is still required.
struct GoalEvidence {
  Goal reserved;
  Gid expected_navigator;
  rmw_gid_t status_sender;
  action_msgs::msg::GoalStatusArray status;
};

namespace detail {
inline void require_goal(const GoalEvidence & proof, int64_t stamp, bool stopping) {
  using Status = action_msgs::msg::GoalStatus;
  if (proof.reserved == Goal{} || gid(proof.status_sender) != proof.expected_navigator)
    throw std::invalid_argument("unbound navigator");
  bool found = false;
  for (const auto & entry : proof.status.status_list) {
    const auto & info = entry.goal_info;
    const bool same = info.goal_id.uuid == proof.reserved;
    if (!same && (entry.status == Status::STATUS_SUCCEEDED ||
                  entry.status == Status::STATUS_CANCELED ||
                  entry.status == Status::STATUS_ABORTED)) continue;
    const bool ending = stopping && (entry.status == Status::STATUS_CANCELING ||
        entry.status == Status::STATUS_SUCCEEDED || entry.status == Status::STATUS_CANCELED ||
        entry.status == Status::STATUS_ABORTED);
    if (!same || found || (entry.status != Status::STATUS_EXECUTING && !ending) ||
        info.stamp.sec <= 0 || info.stamp.nanosec >= 1000000000u ||
        stamp <= int64_t{info.stamp.sec} * 1000000000LL + info.stamp.nanosec)
      throw std::invalid_argument("conflicting or inactive navigator goal");
    found = true;
  }
  if (!found) throw std::invalid_argument("no executing navigator goal");
}
}  // namespace detail

inline void require_executing(const GoalEvidence & proof, int64_t stamp) {
  detail::require_goal(proof, stamp, false);
}

// After explicit revocation only. Validate a trailing Nav2 zero without
// forwarding it to the writer or using it as a board stop observation.
inline int64_t trailing_zero(const geometry_msgs::msg::TwistStamped & msg,
                             const GoalEvidence & proof, const rmw_gid_t & sender,
                             const Gid & expected, int64_t previous, int64_t now) {
  const auto stamp = detail::stamp(msg.header);
  detail::require_goal(proof, stamp, true);
  const auto & v = msg.twist.linear;
  const auto & w = msg.twist.angular;
  if (gid(sender) != expected || stamp <= previous || stamp > now || now-stamp >= 150000000 ||
      (msg.header.frame_id != "base_link" && msg.header.frame_id != "base_footprint") ||
      v.x != 0 || v.y != 0 || v.z != 0 || w.x != 0 || w.y != 0 || w.z != 0)
    throw std::invalid_argument("invalid post-revoke velocity");
  return stamp;
}

inline Twist command(const geometry_msgs::msg::TwistStamped & msg, const GoalEvidence & proof,
                     const rmw_gid_t & sender) {
  const auto & v = msg.twist.linear;
  const auto & w = msg.twist.angular;
  const auto stamp = detail::stamp(msg.header);
  require_executing(proof, stamp);
  if ((msg.header.frame_id != "base_link" && msg.header.frame_id != "base_footprint") ||
      !detail::finite3(v) || !detail::finite3(w) ||
      v.y != 0 || v.z != 0 || w.x != 0 || w.y != 0)
    throw std::invalid_argument("unbound or nonplanar velocity");
  return {proof.reserved, gid(sender), gid(proof.status_sender), stamp, v.x, w.z};
}

inline Scan scan(const sensor_msgs::msg::LaserScan & msg, bool independently_covered) {
  constexpr double turn = 6.283185307179586;
  constexpr double epsilon = 2.e-6;
  const auto n = msg.ranges.size();
  if (msg.header.frame_id != "base_scan" || n < 2 || n > std::numeric_limits<unsigned>::max() ||
      (!msg.intensities.empty() && msg.intensities.size() != n) ||
      !std::isfinite(msg.angle_min) || !std::isfinite(msg.angle_max) ||
      !std::isfinite(msg.angle_increment) || !(msg.angle_increment > 0) ||
      !std::isfinite(msg.range_min) || !std::isfinite(msg.range_max) ||
      !(0 <= msg.range_min && msg.range_min < msg.range_max && msg.range_max > .30f) ||
      !std::isfinite(msg.scan_time) || !std::isfinite(msg.time_increment) ||
      msg.scan_time < 0 || msg.time_increment < 0)
    throw std::invalid_argument("invalid scan metadata");

  const double step = msg.angle_increment;
  const double emitted = (n - 1) * step;
  const double declared = static_cast<double>(msg.angle_max) - msg.angle_min;
  // The LDS-02 may declare a partial interval after its final ray.
  if (step >= turn/2 || emitted >= turn-epsilon || declared > turn+epsilon ||
      declared < emitted-epsilon || declared > emitted+step+epsilon)
    throw std::invalid_argument("inconsistent scan geometry");

  struct Band { int first, last, low_mm, high_mm; };
  constexpr Band bands[] = {{-58,-54,155,165}, {56,59,162,163},
                             {120,121,164,164}, {122,124,192,196}};
  unsigned hits = 0, candidates = 0, boundary_hits = 0;
  bool has_data = false;
  for (size_t i = 0; i < n; ++i) {
    const float r = msg.ranges[i];
    // Even a positive value below range_min must not become free space.
    if (r > 0 && r <= .30f) {
      ++hits;
      // Sensor-frame profile from recurring.post_labels_1228, not a free ray.
      const double bearing = std::remainder(msg.angle_min + i*step, turn)*360/turn;
      const double a = std::nearbyint(bearing);
      const double mm = std::nearbyint(double(r)*1000);
      // Match the parked AMCL window for diagnosis. The raw stop count above
      // includes every return in this window, including a possible obstacle.
      if (bearing >= -57.5 && bearing <= -51.5 && r >= .150f && r < .160f) {
        ++candidates;
        continue;
      }
      for (const auto & band : bands) {
        if (a < band.first || a > band.last) continue;
        if (mm >= band.low_mm && mm <= band.high_mm) ++candidates;
        // Separate the next rounded mm outside a band for diagnosis.
        // No angular widening and no allowance for closer obstacles.
        else if (mm == band.high_mm + 1) ++boundary_hits;
        break;
      }
    }
    // LD08 can advertise 0..100 m. As in split_scan, an LDS-02
    // saturation value or over-range return cannot establish coverage.
    if (r > 0 && r < 8.f && r >= msg.range_min && r <= msg.range_max) has_data = true;
  }
  // Do not derive coverage from an empty near set. Even a full sweep may
  // contain unseen regions. The independent coverage verdict is mandatory.
  const bool usable = independently_covered && has_data && msg.range_min <= .30f &&
                      n * step >= 355./360.*turn && step <= turn/180.+epsilon;
  return {detail::stamp(msg.header), usable, hits, candidates, boundary_hits};
}

struct BoardRead {
  int64_t read_at;  // monotonic nanoseconds before the transaction
  uint32_t board_ms;
  int64_t stamp;  // original ROS stamp of this same read, in ns
  std::array<int32_t, 2> ticks;  // left and right register order
  std::array<int32_t, 2> velocity;
  bool successful;
};

inline Sample sample(const sensor_msgs::msg::JointState & joints,
                     const sensor_msgs::msg::Imu & corrected,
                     const nav_msgs::msg::Odometry & odom, const BoardRead & board) {
  const auto wheel_time = detail::stamp(joints.header);
  const auto imu_time = detail::stamp(corrected.header);
  const auto odom_time = detail::stamp(odom.header);
  if (!board.successful || board.read_at <= 0 || board.stamp != wheel_time ||
      wheel_time != imu_time || wheel_time != odom_time)
    throw std::invalid_argument("unmatched board or sensor data");
  if (joints.header.frame_id != "base_link" || joints.name.size() != 2 ||
      joints.position.size() != 2 || joints.velocity.size() != 2 ||
      (!joints.effort.empty() && joints.effort.size() != 2))
    throw std::invalid_argument("invalid wheel sample");
  const size_t left = joints.name[0] == "wheel_left_joint" ? 0 : 1;
  if (joints.name[left] != "wheel_left_joint" || joints.name[1-left] != "wheel_right_joint")
    throw std::invalid_argument("unknown wheel order");
  for (size_t i = 0; i < 2; ++i) {
    const auto j = i == 0 ? left : 1-left;
    // Jazzy turtlebot3_node sensors/joint_state.hpp RPM_TO_MS.
    constexpr double scale = .229 * .0034557519189487725;
    if (!std::isfinite(joints.position[j]) || !std::isfinite(joints.velocity[j]) ||
        (!joints.effort.empty() && !std::isfinite(joints.effort[j])) ||
        joints.velocity[j] != scale * board.velocity[i])
      throw std::invalid_argument("inconsistent wheel feedback");
  }
  detail::require_imu(corrected);

  const auto & p = odom.pose.pose.position;
  const auto & q = odom.pose.pose.orientation;
  if (odom.header.frame_id != "odom" || odom.child_frame_id != "base_footprint" ||
      !detail::finite3(p) || !detail::unit(q) || !detail::covariance(odom.pose.covariance) ||
      !detail::finite3(odom.twist.twist.linear) || !detail::finite3(odom.twist.twist.angular) ||
      !detail::covariance(odom.twist.covariance))
    throw std::invalid_argument("invalid odometry");
  const double yaw = std::atan2(2*(q.w*q.z + q.x*q.y),
                                q.w*q.w + q.x*q.x - q.y*q.y - q.z*q.z);
  return {board.read_at, board.board_ms, wheel_time, imu_time, odom_time, board.ticks,
          board.velocity, p.x, p.y, yaw};
}

// Capture from the staged Waffle Pi 2.3.7 wrapper immediately after its
// read_data_set(), on the sole reader thread. The wrapper latches guard_fault
// on a failed read while leaving the preceding register image in memory.
class OpenCRFrame {
  BoardRead board_{};
  WheelStatus status_{};
  int voltage_cv_{};

public:
  template<class Device>
  OpenCRFrame(Device & device, int64_t read_started_ns, int64_t header_ns,
              bool check_grant=false) {
    if (device.guard_fault.load() || read_started_ns <= 0 || header_ns <= 0)
      throw std::invalid_argument("invalid OpenCR read");
    const auto board_ms = device.template get_data_from_device<uint32_t>(10, 4);
    if (check_grant) status_=BoardGrant::read(device);
    uint8_t expected_sw1=0;
    if (status_.phase==WheelStatus::reviewing) {
#ifdef MOVEIT_BUTTON_TRIAL
      // Only the offline leg checks this state. No preflight or unscoped
      // read may accept a pressed button, even in a trial build.
      if (status_.event) throw std::invalid_argument("grant during button review");
      expected_sw1=1;
      for (int address=150; address<174; ++address)
        if (device.template get_data_from_device<uint8_t>(address,1))
          throw std::invalid_argument("residual command during button review");
#else
      throw std::invalid_argument("unexpected button review");
#endif
    }
    voltage_cv_ = device.template get_data_from_device<int32_t>(42, 4);
    if (device.template get_data_from_device<uint8_t>(18, 1) != 0 ||
        device.template get_data_from_device<uint8_t>(26, 1) != expected_sw1 ||
        device.template get_data_from_device<uint8_t>(27, 1) != 0 ||
        device.template get_data_from_device<uint8_t>(59, 1) != 0 ||
        device.template get_data_from_device<uint8_t>(149, 1) != 1 ||
        voltage_cv_ < 1120 || voltage_cv_ > 1300)
      throw std::invalid_argument("OpenCR interlock");
    board_ = {read_started_ns, board_ms, header_ns,
              {device.template get_data_from_device<int32_t>(136, 4),
               device.template get_data_from_device<int32_t>(140, 4)},
              {device.template get_data_from_device<int32_t>(128, 4),
               device.template get_data_from_device<int32_t>(132, 4)}, true};
    if ((expected_sw1 && (board_.velocity[0] || board_.velocity[1])) ||
        device.template get_data_from_device<uint32_t>(10, 4) != board_ms ||
        device.guard_fault.load()) throw std::invalid_argument("inconsistent OpenCR read");
  }

  // Source identities and independent telemetry health remain mandatory.
  const BoardRead & board() const {return board_;}
  WheelStatus status() const {return status_;}

  void match(Input & in, const sensor_msgs::msg::JointState & joints,
             const sensor_msgs::msg::Imu & corrected, const nav_msgs::msg::Odometry & odom) const {
    in.board_ok = in.torque_on = in.buttons_clear = false;
    in.sample.reset();
    in.sample = sample(joints, corrected, odom, board_);
    in.voltage_cv = voltage_cv_;
    in.board_ok = in.torque_on = in.buttons_clear = true;
  }
};
}  // namespace moveit_guard::continuous::ros_input
