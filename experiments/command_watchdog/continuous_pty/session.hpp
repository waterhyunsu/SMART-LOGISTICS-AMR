// Standalone model for a synthetic PTY peer. No ROS or OpenCR wire format.
#pragma once
#if !defined(MOVEIT_CONTINUOUS_PTY_TEST) || MOVEIT_CONTINUOUS_PTY_TEST != 1
#error "Only the explicitly opted-in continuous PTY experiment may include this file"
#endif

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <optional>

#include "../feedback_guard.hpp"
#include "../stream_window.hpp"

namespace moveit_guard::continuous_pty {
constexpr int64_t ms = 1000000;
constexpr int64_t period_limit = 100 * ms;
constexpr int64_t duration_limit = 8000 * ms;
constexpr double distance_limit = .12;

struct Velocity {
  double linear = 0, angular = 0;
  bool zero() const { return linear == 0 && angular == 0; }
};
struct CommandSample {
  int64_t stamp;  // wall time, ns
  Velocity velocity;
};
struct Approval {
  uint64_t goal;       // unique goal attempt, not a waypoint name
  int64_t requested;   // monotonic time, ns
};
struct Scan {
  int64_t stamp;
  bool clear;
};
struct Input {
  // Synthetic observations, supplied even when the command source is silent.
  uint64_t goal, sender, sensor_source;
  unsigned publishers;
  bool active, unique_sensors, board_ok, imu_ok, odom_ok, interlocks_ok, watchdog_ok;
  uint64_t ack;       // PTY peer's last observed output sequence
  int64_t ack_at;     // monotonic time of the reply, zero before first write
  int64_t read_at;    // monotonic start of the wheel read
  int64_t wheel_stamp, imu_stamp, odom_stamp;  // matched wall-clock samples
  bool wheels_zero;
  std::array<int32_t, 2> ticks;
  double x, y;        // synthetic odometry in metres
  std::optional<Scan> scan;
  std::optional<CommandSample> command;
  std::optional<Approval> manual;
};

enum class State { locked, approved, ready, driving, ended };
enum class Reason { none, clock, watchdog, ack, identity, sensor, approval,
                    command, timeout, distance, stop };

class Session {
  const uint64_t goal_, sender_, sensor_source_;
  State state_ = State::locked;
  Reason reason_ = Reason::none;
  StopEvidence stop_;
  Velocity output_{};
  Time origin_{}, previous_{};
  uint64_t sequence_ = 0;
  int64_t last_read_ = 0;
  StreamWindow wheel_ = StreamWindow::wheels(), scan_ = StreamWindow::scan();
  int64_t last_stamp_ = 0, received_ = 0, remaining_ = 0;
  int64_t eligible_ = 0, requested_ = 0, approved_wall_ = 0;
  int zeros_ = 0;
  double x_ = 0, y_ = 0, measured_ = 0, commanded_ = 0;

  Velocity end(Reason why) {
    state_ = State::ended;
    reason_ = why;
    return output_ = {};
  }
  static bool fresh(int64_t now, int64_t stamp, int64_t age) {
    return stamp > 0 && stamp <= now && now - stamp < age;
  }
  bool sensors(Time t, const Input & in) {
    if (!in.board_ok || !in.imu_ok || !in.odom_ok || !in.interlocks_ok ||
        !std::isfinite(in.x) || !std::isfinite(in.y) ||
        !fresh(t.mono, in.read_at, 180*ms) || in.read_at <= last_read_ ||
        (last_read_ && !fresh(t.mono, last_read_, 180*ms)) ||
        in.wheel_stamp != in.imu_stamp || in.wheel_stamp != in.odom_stamp ||
        !wheel_.advance(t.mono, t.wall, in.wheel_stamp)) return false;
    if (in.scan && (!in.scan->clear || !scan_.advance(t.mono, t.wall, in.scan->stamp)))
      return false;
    if (!scan_.current(t.mono, t.wall)) return false;
    if (last_read_) measured_ += std::hypot(in.x-x_, in.y-y_);
    x_ = in.x;
    y_ = in.y;
    last_read_ = in.read_at;
    return true;
  }

public:
  Session(uint64_t goal, uint64_t sender, uint64_t sensor_source)
  : goal_(goal), sender_(sender), sensor_source_(sensor_source) {}
  Session(const Session &) = delete;
  Session & operator=(const Session &) = delete;
  State state() const { return state_; }
  Reason reason() const { return reason_; }

  // One serialized watchdog cycle, independent of command arrival. Each call
  // consumes at most one new command. A stopped session has no reset path.
  Velocity step(Time t, const Input & in) {
    if (state_ == State::ended) return {};
    if (t.mono <= 0 || t.wall <= 0) return end(Reason::clock);
    if (!sequence_) origin_ = t;
    if (sequence_ && (t.mono <= previous_.mono || t.wall <= previous_.wall ||
        std::abs((t.wall-origin_.wall)-(t.mono-origin_.mono)) > 30*ms ||
        std::abs((t.wall-previous_.wall)-(t.mono-previous_.mono)) > 30*ms))
      return end(Reason::clock);
    if (!in.watchdog_ok || (sequence_ && t.mono-previous_.mono >= period_limit))
      return end(Reason::watchdog);
    if (!goal_ || !sender_ || !sensor_source_ || !in.active || in.goal != goal_ ||
        in.sender != sender_ || in.publishers != 1 || !in.unique_sensors ||
        in.sensor_source != sensor_source_) return end(Reason::identity);
    if (in.ack != sequence_ || (!sequence_ && in.ack_at) ||
        (sequence_ && (in.ack_at < previous_.mono || in.ack_at > t.mono)))
      return end(Reason::ack);
    if (!sensors(t, in)) return end(Reason::sensor);
    if (sequence_) commanded_ += output_.linear * ((t.mono-previous_.mono)*1e-9);
    if (state_ != State::driving) {
      if (sequence_) stop_.zero_ack(in.ack_at);
      const bool stable = stop_.wheels(in.read_at, t.mono, in.wheels_zero, in.ticks);
      if (!stable) {
        if (state_ != State::locked) return end(Reason::sensor);
        zeros_ = 0;
        eligible_ = 0;
      }
      if (measured_ > .002) return end(Reason::sensor);
    }
    ++sequence_;
    previous_ = t;
    if (last_stamp_ && (t.mono-received_ >= remaining_ || t.wall-last_stamp_ >= 200*ms))
      return end(Reason::timeout);
    if (requested_ && (t.mono-requested_ >= duration_limit ||
        (state_ != State::driving && t.mono-requested_ >= 750*ms))) return end(Reason::timeout);
    if (in.manual) {
      const auto p = *in.manual;
      if (state_ != State::locked || p.goal != goal_ || zeros_ < 3 || p.requested < eligible_ ||
          !stop_.ready(p.requested) || !fresh(t.mono, p.requested, 100*ms))
        return end(Reason::approval);
      requested_ = p.requested;
      approved_wall_ = t.wall;
      state_ = State::approved;
    }
    if (in.command) {
      const auto [stamp, cmd] = *in.command;
      if (!fresh(t.wall, stamp, 150*ms) || stamp <= last_stamp_ ||
          !std::isfinite(cmd.linear) || !std::isfinite(cmd.angular) ||
          cmd.linear < 0 || cmd.linear > .03 || std::abs(cmd.angular) > .10)
        return end(Reason::command);
      last_stamp_ = stamp;
      received_ = t.mono;
      remaining_ = 200*ms - (t.wall-stamp);
      if (cmd.zero()) {
        if (state_ == State::driving) return end(Reason::stop);
        if (zeros_ < 3 && ++zeros_ == 3) eligible_ = t.mono;
        if (state_ == State::approved && stamp > approved_wall_) state_ = State::ready;
      } else {
        if (state_ != State::ready && state_ != State::driving) return end(Reason::approval);
        state_ = State::driving;
        output_ = cmd;
      }
    }
    // Reserve one maximum watchdog period. Changing a curve must never
    // reset the integrated path, the measured path or the approval time.
    if (state_ == State::driving && t.mono-requested_ + period_limit > duration_limit)
      return end(Reason::timeout);
    if (std::max(commanded_, measured_) + output_.linear*(period_limit*1e-9) >= distance_limit)
      return end(Reason::distance);
    return output_;
  }
};
}  // namespace moveit_guard::continuous_pty
