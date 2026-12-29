// One serialized receiver per leg. No graph, device access or command output.
#pragma once
#include "ros_input.hpp"
#include <deque>

namespace moveit_guard::continuous::ros_input {

class FeedbackJoin {
  using Imu = sensor_msgs::msg::Imu;
  using Wheels = sensor_msgs::msg::JointState;
  using Odom = nav_msgs::msg::Odometry;

  struct Pending {
    OpenCRFrame read;
    std::optional<Imu> raw, corrected;
    std::optional<Wheels> wheels;
    std::optional<Odom> odom;
    explicit Pending(const OpenCRFrame & frame) : read(frame) {}
  };
  const Telemetry::Sources expected_;
  std::deque<Pending> pending_;
  BoardRead last_{};
  bool failed_ = false;

  template<class F>
  void checked(F action) {
    if (failed_) throw std::invalid_argument("feedback already invalidated");
    // Any exception, including conversion errors, invalidates the whole leg.
    failed_ = true;
    action();
    failed_ = false;
  }

  template<class Msg>
  void receive(Telemetry::Source stream, const Msg & msg, const rmw_gid_t & sender,
               std::optional<Msg> Pending::* field) {
    checked([&] {
      // Streams may interleave. Within one stream the next callback must
      // correspond exactly to the oldest read missing that stream.
      auto next = std::find_if(pending_.begin(), pending_.end(),
                               [&](const Pending & p) {return !(p.*field);});
      if (next == pending_.end() || gid(sender) != expected_[stream] ||
          detail::stamp(msg.header) != next->read.board().stamp)
        throw std::invalid_argument("unknown, missing or repeated feedback");
      (*next).*field = msg;
    });
  }

public:
  explicit FeedbackJoin(const Telemetry::Sources & pinned) : expected_(pinned) {
    for (const auto & g : pinned)
      if (g.size() != sizeof(rmw_gid_t::data) || g.find_first_not_of(char(0)) == Gid::npos ||
          std::count(pinned.begin(), pinned.end(), g) != 1)
        throw std::invalid_argument("missing or shared sensor publisher");
  }
  FeedbackJoin(const FeedbackJoin &) = delete;
  FeedbackJoin & operator=(const FeedbackJoin &) = delete;

  void capture(const OpenCRFrame & frame) {
    checked([&] {
      const auto & b = frame.board();
      // At 20 Hz at most four reads fit in the existing 180 ms interval.
      if (pending_.size() >= 4 || b.stamp <= last_.stamp ||
          classify_feedback(last_.board_ms, b.board_ms, last_.read_at, b.read_at).reason)
        throw std::invalid_argument("invalid or backlogged OpenCR reads");
      pending_.emplace_back(frame);
      last_ = b;
    });
  }
  void raw(const Imu & msg, const rmw_gid_t & from) {
    receive(Telemetry::raw, msg, from, &Pending::raw);
  }
  void joints(const Wheels & msg, const rmw_gid_t & from) {
    receive(Telemetry::joints, msg, from, &Pending::wheels);
  }
  void corrected(const Imu & msg, const rmw_gid_t & from) {
    receive(Telemetry::corrected, msg, from, &Pending::corrected);
  }
  void odometry(const Odom & msg, const rmw_gid_t & from) {
    receive(Telemetry::odom, msg, from, &Pending::odom);
  }

  // False means incomplete, not permission to reuse a sample. Supply a
  // fresh graph check in the input. Session still checks expiry at write.
  bool take(int64_t mono_ns, Input & in) {
    in.telemetry_ok = in.board_ok = in.torque_on = in.buttons_clear = false;
    in.sample.reset();
    in.voltage_cv = 0;
    checked([&] {
      if (!in.unique_sensors || in.sources.sensors != expected_)
        throw std::invalid_argument("sensor graph changed");
      if (pending_.empty()) return;
      const auto & p = pending_.front();
      const auto start = p.read.board().read_at;
      if (mono_ns < start || mono_ns - start >= 180000000)
        throw std::invalid_argument("expired pending feedback");
      if (!p.raw || !p.wheels || !p.corrected || !p.odom) return;
      detail::require_imu(*p.raw);
      // The yaw corrector can change orientation and zero gyro Z only.
      const auto & a = *p.raw;
      const auto & b = *p.corrected;
      const auto & q = a.orientation;
      const auto & r = b.orientation;
      // r * conjugate(q) is a pure rotation about world Z in yaw.py.
      const double x = r.x*q.w - r.w*q.x - r.y*q.z + r.z*q.y;
      const double y = r.y*q.w - r.w*q.y + r.x*q.z - r.z*q.x;
      if (std::hypot(x, y) > 1e-9 || a.linear_acceleration != b.linear_acceleration ||
          a.angular_velocity.x != b.angular_velocity.x ||
          a.angular_velocity.y != b.angular_velocity.y ||
          (b.angular_velocity.z != 0 && a.angular_velocity.z != b.angular_velocity.z) ||
          a.orientation_covariance != b.orientation_covariance ||
          a.angular_velocity_covariance != b.angular_velocity_covariance ||
          a.linear_acceleration_covariance != b.linear_acceleration_covariance)
        throw std::invalid_argument("inconsistent raw and corrected IMU");
      p.read.match(in, *p.wheels, b, *p.odom);
      pending_.pop_front();
      in.telemetry_ok = true;
    });
    return in.telemetry_ok;
  }
};
}  // namespace moveit_guard::continuous::ros_input
