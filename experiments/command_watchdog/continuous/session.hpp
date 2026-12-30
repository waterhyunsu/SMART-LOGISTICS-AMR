// One target attempt. In-memory decisions only. No ROS, serial or torque control.
#pragma once
#include "../feedback_guard.hpp"
#include "../stream_window.hpp"
#include "leg_budget.hpp"
#include <optional>
#include <utility>

namespace moveit_guard::continuous {
using Gid = std::string;  // complete binary rmw_gid_t data, including zero bytes
struct Binding {
  Goal goal{};
  Gid sender;
  Telemetry::Sources sensors{};  // raw, joints, corrected, odom
  Gid laser;
  Gid navigator;  // action status publisher pinned when the goal is reserved
};

struct Twist {
  Goal goal{};
  Gid sender;
  Gid navigator;
  int64_t stamp = 0;  // source wall ns
  double linear = 0, angular = 0;  // m/s, rad/s
  double linear_y = 0, linear_z = 0, angular_x = 0, angular_y = 0;
};
struct Approval {
  Goal goal{};
  int64_t requested = 0;  // local monotonic ns
  Goal plan_id{};  // required only for the separate planned-leg trial
};
struct Sample {
  int64_t read_at = 0;  // monotonic ns, beginning of the board read
  uint32_t board_ms = 0;
  int64_t wheel_stamp = 0, imu_stamp = 0, odom_stamp = 0;  // wall ns
  std::array<int32_t, 2> ticks{};
  std::array<int32_t, 2> velocity{};  // OpenCR velocity registers, left then right
  double x = 0, y = 0, yaw = 0;  // odometry (m, m, rad)
};
struct Scan {
  int64_t stamp = 0;  // source wall ns
  bool coverage_ok = false;
  unsigned raw_near_hits = 0;  // all raw positives <= 0.30 m, including candidate pairs
  unsigned post_candidates = 0;  // subset only, never subtract from the stop count
  unsigned post_boundary_hits = 0;  // outside the band, diagnostic only; still an obstacle
};
// F75 only. Onboard also carries the original Nav2 lifecycle query time.
// A new wheel group cannot renew the oldest contributing observation.
struct FieldTimes {
  int64_t source_ns{}, decision_ns{}, lifecycle_ns{};
  bool current(int64_t now) const {
    return source_ns>0 && source_ns<=decision_ns && decision_ns<=now &&
           now-source_ns<180000000 && now-decision_ns<100000000 &&
           (!lifecycle_ns || (lifecycle_ns>0 && lifecycle_ns<=now && now-lifecycle_ns<100000000));
  }
  bool follows(const FieldTimes &old) const {
    return source_ns>=old.source_ns && decision_ns>old.decision_ns &&
           (!old.source_ns || bool(lifecycle_ns)==bool(old.lifecycle_ns)) &&
           lifecycle_ns>=old.lifecycle_ns;
  }
  bool same(const FieldTimes &old) const {
    return source_ns==old.source_ns && decision_ns==old.decision_ns &&
           lifecycle_ns==old.lifecycle_ns;
  }
};
struct Input {
  Binding sources;  // verified identities, not the configured expectations
  unsigned publishers = 0;
  bool active = false, unique_sensors = false, watchdog_ok = false;
  bool interlocks_ok = false, clearance_ok = false, localized = false;
  bool board_ok = false, torque_on = false, buttons_clear = false, telemetry_ok = false;
  int voltage_cv = 0;  // centivolts
  uint64_t ack = 0;
  int64_t ack_at = 0;  // previous sequence's write ACK, monotonic ns
  std::optional<Sample> sample;
  std::optional<Scan> scan;
  std::optional<Twist> command;
  std::optional<Approval> manual;
  std::optional<PlanSample> plan;
  std::optional<FieldTimes> field{};
};

enum class State { locked, approved, ready, driving, ended };
enum class Reason { none, clock, watchdog, ack, identity, sensor, obstacle, interlock,
                    approval, command, timeout, distance, turn, stop, stall, plan, post_unverified };

namespace detail {
// Charge the larger of issued travel and observed travel, including coast-down.
struct Travel {
  double observed = 0, issued = 0;
  void odometry(double dx, double dy) { observed += std::hypot(dx, dy); }
  void integrate(double speed_mps, double seconds) { issued += speed_mps * seconds; }
  bool exhausted(double limit_m, double reserved_m = 0) const {
    return std::max(observed, issued) + reserved_m >= limit_m;
  }
};
}  // namespace detail

class Session {
  friend class DriverCycle;
  static constexpr int64_t ms = 1000000;
  static constexpr int64_t period = 100*ms;
  static constexpr int64_t approval_window = 5000*ms;
  // Trial budgets per leg. Reserve one watchdog period before each return.
  static constexpr double turn_rad = 6.65, pi = 3.141592653589793;
  const std::optional<LegPlan> plan_;
  const LegBudget budget_{.90, 105};
  int64_t plan_stamp_ = 0;
  const Binding expected_;
  State state_ = State::locked;
  Reason reason_ = Reason::none;
  StopEvidence stop_;
  StreamWindow wheel_ = StreamWindow::wheels(), scan_ = StreamWindow::scan();
  Sample last_{};
  std::optional<FieldTimes> field_;
  struct CommandLease {
    Time received{};
    int64_t stamp = 0;
    bool current(Time t) const {
      return t.wall-stamp < 200*ms &&
             t.mono-received.mono < 200*ms-(received.wall-stamp);
    }
  };
  CommandLease command_{};
  Time origin_{}, previous_{}, approved_{};
  int64_t zero_ready_ = 0;
  std::array<int64_t,2> motion_at_{};
  std::array<int32_t,2> motion_ticks_{};
  uint64_t sequence_ = 0;
  unsigned zeros_ = 0;
  Command output_{};
  detail::Travel travel_;
  double turn_ = 0, issued_turn_ = 0;

  static bool valid(const Gid & g) {
    return (g.size() == 16 || g.size() == 24) &&
           g.find_first_not_of(char(0)) != std::string::npos;
  }
  static bool fresh(int64_t now, int64_t then, int64_t age) {
    return then > 0 && then <= now && now - then < age;
  }
  static bool consistent(Time t, Time base) {
    return t.mono >= base.mono && t.wall >= base.wall &&
           std::abs((t.wall-base.wall)-(t.mono-base.mono)) <= 30*ms;
  }
  bool plan_current(Time t, int64_t stamp) const {
    return !plan_ || fresh(t.mono, stamp, 180*ms);
  }
  Reason check_plan(Time t, const Input & in) {
    if (!plan_) return in.plan ? Reason::plan : Reason::none;
    if (!in.plan || (plan_stamp_ && !plan_current(t, plan_stamp_))) return Reason::plan;
    const auto & sample = *in.plan;
    if (sample.goal_id != expected_.goal || sample.plan_id != plan_->plan_id ||
        sample.revision != plan_->revision || !plan_current(t, sample.stamp) ||
        sample.stamp <= plan_stamp_ ||
        (!plan_stamp_ && sample.remaining_m != plan_->planned_m) ||
        !(sample.remaining_m >= 0 && sample.remaining_m <= 5.)) return Reason::plan;
    // A replan cannot enlarge the initial grant. Reserve 100 ms at full speed.
    if (std::max(travel_.issued, travel_.observed) + sample.remaining_m + .003 >= budget_.distance_m)
      return Reason::distance;
    if (std::max(turn_, issued_turn_) + .01 >= turn_rad) return Reason::turn;
    const double elapsed = (t.mono-origin_.mono)*1e-9;
    if (elapsed + sample.remaining_m/.03 + .10 >= budget_.duration_s) return Reason::timeout;
    plan_stamp_ = sample.stamp;
    return Reason::none;
  }
  bool identity(const Input & in) const {
    const auto & actual = in.sources;
    return in.publishers == 1 && in.unique_sensors &&
      actual.goal != Goal{} && actual.goal == expected_.goal &&
      valid(actual.sender) && actual.sender == expected_.sender &&
      valid(actual.laser) && actual.laser == expected_.laser &&
      valid(actual.navigator) && actual.navigator == expected_.navigator &&
      actual.sensors == expected_.sensors &&
      std::all_of(actual.sensors.begin(), actual.sensors.end(), valid);
  }
  bool feedback(Time t, const Sample & s) {
    if (!fresh(t.mono, s.read_at, 180*ms) ||
        classify_feedback(last_.board_ms, s.board_ms, last_.read_at, s.read_at).reason ||
        s.wheel_stamp != s.imu_stamp || s.wheel_stamp != s.odom_stamp ||
        !wheel_.advance(t.mono, t.wall, s.wheel_stamp) ||
        !std::isfinite(s.x) || !std::isfinite(s.y) || !(std::abs(s.yaw) <= pi)) return false;
    if (last_.read_at) {
      travel_.odometry(s.x-last_.x, s.y-last_.y);
      turn_ += std::abs(std::remainder(s.yaw-last_.yaw, 2*pi));
    }
    if (state_ == State::driving) {
      // Waffle Pi separation is 0.287 m. A moving wheel cannot vouch for
      // its peer, nor can jitter within the two-tick stationary band.
      for (size_t i=0; i<2; ++i) {
        const double speed = output_.linear + (i ? .1435 : -.1435)*output_.angular;
        const auto delta = static_cast<int64_t>(s.ticks[i]) - motion_ticks_[i];
        if (s.read_at > motion_at_[i] && speed*s.velocity[i] > 0 &&
            std::abs(delta) > 2 && speed*delta > 0) {
          motion_at_[i] = s.read_at;
          motion_ticks_[i] = s.ticks[i];
        }
      }
    } else if (state_ != State::ended) {
      if (s.velocity[0] || s.velocity[1] || travel_.observed > .002 || turn_ > .01) return false;
      // The first baseline has no confirmed prior zero and cannot count.
      if (sequence_ && !stop_.wheels(s.read_at, t.mono, true, s.ticks)) return false;
    }
    last_ = s;
    return true;
  }
  Reason consume(Time t, const Twist & cmd) {
    if (cmd.goal != expected_.goal || cmd.sender != expected_.sender ||
        cmd.navigator != expected_.navigator) return Reason::identity;
    if (!fresh(t.wall, cmd.stamp, 150*ms) || cmd.stamp <= command_.stamp ||
        cmd.linear_y != 0 || cmd.linear_z != 0 || cmd.angular_x != 0 || cmd.angular_y != 0 ||
        !std::isfinite(cmd.linear) || !std::isfinite(cmd.angular) ||
        cmd.linear < 0 || cmd.linear > .03 || std::abs(cmd.angular) > .10 ||
        (cmd.linear != 0 && cmd.linear < .01) ||
        (cmd.angular != 0 && std::abs(cmd.angular) < .01)) return Reason::command;
    command_ = {t, cmd.stamp};
    if (cmd.linear == 0 && cmd.angular == 0) {
      if (state_ == State::driving) return Reason::stop;
      if (zeros_ < 3 && ++zeros_ == 3) zero_ready_ = t.mono;
      if (state_ == State::approved && cmd.stamp > approved_.wall) state_ = State::ready;
    } else {
      if (state_ != State::ready && state_ != State::driving) return Reason::approval;
      if (state_ == State::ready) {
        motion_at_.fill(t.mono);
        motion_ticks_ = last_.ticks;
      }
      state_ = State::driving;
      stop_.motion();
      // Match v5 truncation. Never round a request up to the smallest speed.
      output_ = {static_cast<int32_t>(100*cmd.linear), static_cast<int32_t>(100*cmd.angular)};
    }
    return Reason::none;
  }
  Command end(Reason why) {
    reason_ = why;
    state_ = State::ended;
    return output_ = {};
  }

public:
  explicit Session(Binding expected) : expected_(std::move(expected)) {}
  // Explicit offline variant. Invalid inputs latch instead of falling back.
  Session(Binding expected, LegPlan plan)
    : plan_(std::move(plan)), budget_(estimate_leg(*plan_).value_or(LegBudget{})),
      expected_(std::move(expected)) {
    if (!budget_.duration_s || plan_->goal_id != expected_.goal) end(Reason::plan);
  }
  Session(const Session &) = delete;
  Session & operator=(const Session &) = delete;
  State state() const { return state_; }
  Reason reason() const { return reason_; }
  uint64_t sequence() const { return sequence_; }

  // Recheck the original command and sensor deadlines at write completion.
  // A late ACK cannot renew a command selected just before expiration.
  bool output_current(Time t) const {
    return state_ == State::driving && observations_current(t) &&
        command_.current(t) && motion_current(t) && plan_current(t, plan_stamp_);
  }

  // Single owner. The caller must poll independently of any command callbacks.
  // Do not queue outputs. A nonzero decision is valid only for this poll.
  Command step(Time t, const Input & in) {
    return state_ == State::ended ? Command{} : advance(t, in, false);
  }

private:
  bool motion_current(Time t) const {
    return t.mono-std::min(motion_at_[0], motion_at_[1]) < 500*ms;
  }

  bool observations_current(Time t) const {
    return consistent(t, previous_) && consistent(t, origin_) && t.mono-previous_.mono < period &&
        (!field_ || field_->current(t.mono)) &&
        fresh(t.mono, last_.read_at, 180*ms) && wheel_.current(t.mono, t.wall) &&
        scan_.current(t.mono, t.wall);
  }

  // Only consume() records zero_ready_, after three validated Nav2 zeros.
  // Idle SDK writes and the first baseline read cannot create a grant.
  bool accepts_input(int64_t requested) const {
    return state_ == State::locked && zero_ready_ && requested >= zero_ready_ &&
        stop_.ready(requested);
  }

  Command stopped_tick(Time t) {
    // Count the last motion interval and coast-down, without reserving
    // another motion period. A late stop cannot undo an overrun.
    if (travel_.exhausted(budget_.distance_m)) return end(Reason::distance);
    if (std::max(turn_, issued_turn_) >= turn_rad) return end(Reason::turn);
    previous_ = t;
    ++sequence_;
    return end(Reason::stop);
  }

  // Only the watchdog continues to consume stop telemetry after
  // revocation. A terminal fault must never turn into a normal stop.
  Command advance(Time t, const Input & in, bool revoked) {
    if (state_ == State::ended && (!revoked || reason_ != Reason::stop)) return {};
    if (revoked && (in.command || in.manual)) return end(Reason::command);
    if (t.mono <= 0 || t.wall <= 0) return end(Reason::clock);
    if (!sequence_) origin_ = t;
    if (sequence_ && (t.mono <= previous_.mono || t.wall <= previous_.wall ||
        !consistent(t, origin_) || !consistent(t, previous_))) return end(Reason::clock);
    if (!in.watchdog_ok || (sequence_ && t.mono-previous_.mono >= period))
      return end(Reason::watchdog);
    // Never switch the proof contract or replace an expired observation.
    // The writer's asynchronous revoke retains the last timestamps exactly.
    if ((sequence_ && bool(in.field)!=bool(field_)) || (field_ && !field_->current(t.mono)))
      return end(Reason::timeout);
    if (in.field) {
      if (!in.field->current(t.mono) ||
          (in.sample ? in.field->decision_ns>in.sample->read_at ||
                       (field_ && !in.field->follows(*field_))
                     : !revoked || !field_ || !in.field->same(*field_)))
        return end(Reason::timeout);
      field_=in.field;
    }
    if ((!revoked && !in.active) || !identity(in)) return end(Reason::identity);
    if (!in.interlocks_ok || !in.localized || !in.torque_on || !in.buttons_clear ||
        !in.board_ok || in.voltage_cv < 1120 || in.voltage_cv > 1300)
      return end(Reason::interlock);
    if (in.scan && in.scan->post_candidates > in.scan->raw_near_hits)
      return end(Reason::sensor);
    if (!in.clearance_ok || (in.scan && !in.scan->coverage_ok))
      return end(Reason::obstacle);
    if (in.scan && in.scan->raw_near_hits)
      return end(in.scan->raw_near_hits == in.scan->post_candidates
                 ? Reason::post_unverified : Reason::obstacle);
    if (in.ack != sequence_ || (!sequence_ && in.ack_at) ||
        (sequence_ && (in.ack_at < previous_.mono || in.ack_at > t.mono)))
      return end(Reason::ack);
    // Check before consuming a late report. Neither an updated setpoint nor
    // an arriving wheel sample may renew an already expired motion interval.
    if (state_ == State::driving && !motion_current(t))
      return end(Reason::stall);
    if (sequence_) {
      if (state_ != State::driving && state_ != State::ended) stop_.zero_ack(in.ack_at);
      const double dt = (t.mono-previous_.mono)*1e-9;
      travel_.integrate(output_.linear*.01, dt);
      issued_turn_ += std::abs(output_.angular)*.01*dt;
    }
    if (!in.telemetry_ok || (last_.read_at && !fresh(t.mono, last_.read_at, 180*ms)) ||
        (in.sample && !feedback(t, *in.sample)) || !wheel_.current(t.mono, t.wall) ||
        (in.scan && !scan_.advance(t.mono, t.wall, in.scan->stamp)) ||
        !scan_.current(t.mono, t.wall)) return end(Reason::sensor);

    if (state_ == State::ended) return stopped_tick(t);
    // Do not let a replacement sample or a clock adjustment renew an expired lease.
    if (command_.stamp && !command_.current(t)) return end(Reason::timeout);
    if ((!approved_.mono && t.mono-origin_.mono >= approval_window) ||
        (approved_.mono && (t.mono-approved_.mono >= budget_.duration_s*1000*ms-period ||
         (state_ != State::driving && t.mono-approved_.mono >= 750*ms))))
      return end(Reason::timeout);

    if (revoked) return stopped_tick(t);
    const auto plan_result = check_plan(t, in);
    if (plan_result != Reason::none) return end(plan_result);

    if (in.manual) {
      const auto & p = *in.manual;
      if (p.goal != expected_.goal ||
          p.plan_id != (plan_ ? plan_->plan_id : Goal{}) ||
          !fresh(t.mono, p.requested, period) || !accepts_input(p.requested))
        return end(Reason::approval);
      approved_ = {p.requested, t.wall};
      state_ = State::approved;
    }
    if (in.command) {
      const auto result = consume(t, *in.command);
      if (result == Reason::stop) return stopped_tick(t);
      if (result != Reason::none) return end(result);
    }
    if (travel_.exhausted(budget_.distance_m, output_.linear*.01*(period*1e-9)))
      return end(Reason::distance);
    if (std::max(turn_, issued_turn_) + std::abs(output_.angular)*.01*(period*1e-9) >= turn_rad)
      return end(Reason::turn);
    previous_ = t;
    ++sequence_;
    return output_;
  }
};
}  // namespace moveit_guard::continuous
