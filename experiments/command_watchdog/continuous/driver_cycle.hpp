// Single writer, one goal. No device open, torque changes or arm interface.
// Bind to the staged SDK's synchronous write_guarded contract only in a
// separately reviewed build. Default v5 and its one-second limit are unchanged.
#pragma once
#include <atomic>
#include <cstring>
#include "session.hpp"

namespace moveit_guard::continuous {
enum class StopState { pending, confirmed, fault };
struct StopReport {
  Goal goal;
  Gid navigator;
  StopState state;
  int64_t zero_ack_at, last_read_at, checked_at;  // monotonic ns
};

class DriverCycle {
  Session session_;
  std::atomic<bool> revoked_{false};
  uint64_t acknowledged_ = 0;
  Time last_ack_{}, zero_ack_{};
  Command written_{};
  StopEvidence stopped_;

  bool faulted() const {
    return session_.state() == State::ended && session_.reason() != Reason::stop;
  }
  void fault(Reason why) {
    revoke();
    if (!faulted()) session_.end(why);
  }

  // A sample already in flight when zero was acknowledged is not evidence.
  // Allow coast-down, but any movement *after* confirmation voids the handoff.
  void observe_stop(const Sample & s, Time now) {
    if (s.read_at <= zero_ack_.mono || s.wheel_stamp <= zero_ack_.wall) return;
    const bool was_stopped = stopped_.ready(now.mono);
    if (!stopped_.wheels(s.read_at, now.mono, !s.velocity[0] && !s.velocity[1], s.ticks)
        && was_stopped) fault(Reason::sensor);
  }

  template<class Device>
  bool fail(Device & device, Reason why = Reason::ack) {
    fault(why);
    device.guard_fault.store(true);
    // One best effort stop through the same writer, never assume receipt.
    try {
      device.write_guarded([](uint8_t * bytes) { std::memset(bytes, 0, 24); });
    } catch (...) {}
    return false;
  }

public:
  explicit DriverCycle(Binding binding) : session_(std::move(binding)) {}
  DriverCycle(Binding binding, LegPlan plan)
    : session_(std::move(binding), std::move(plan)) {}
  void revoke() { revoked_.store(true); }
  State state() const { return revoked_.load() ? State::ended : session_.state(); }
  // Snapshot only while holding the writer lock. Never echo a requested
  // velocity as the actual, quantized SDK output.
  Command written() const {return written_;}
  int64_t written_at() const {return last_ack_.mono;}
  Reason reason() const { return session_.reason(); }

  // The independent writer checks this even when its input source is silent.
  // Never rewrite the last frame or advance its stamps while waiting.
  bool current(Time t) const {
    if (faulted() || !last_ack_.mono || !Session::consistent(t, last_ack_) ||
        !session_.observations_current(t)) return false;
    return session_.state() != State::driving || session_.output_current(t);
  }

  // Do not refresh a device heartbeat while the last nonzero write may
  // still be held after cancellation, even before the writer wakes up.
  bool can_heartbeat(Time t) const {
    return current(t) && (!revoked_.load() || zero_ack_.mono);
  }

  // Both the supervisor and the board must have seen their post-approval zero.
  bool motion_ready(Time t) const {
    return !revoked_.load() && session_.state()==State::ready && current(t) &&
        !written_.linear && !written_.angular && session_.command_.current(t) &&
        session_.plan_current(t, session_.plan_stamp_);
  }

  // Snapshot under the writer lock. This is only a prompt for a fresh input.
  bool armed_input(Time t) const {
    return !revoked_.load() && session_.accepts_input(t.mono) && current(t) &&
        !written_.linear && !written_.angular && session_.command_.current(t) &&
        session_.plan_current(t, session_.plan_stamp_) &&
        t.mono-session_.origin_.mono < Session::approval_window;
  }

  // Writer thread only. A failed upstream observation or expiry during
  // silence must stop the device even if no replacement input ever arrives.
  template<class Device>
  void abort(Device & device, Reason reason) {
    fail(device, reason == Reason::stop || reason == Reason::none ? Reason::watchdog : reason);
  }

  // Called by the same watchdog thread as poll, never by an asynchronous
  // cancel callback. This report is wheel evidence, not release permission.
  StopReport stop_report(Time now) const {
    auto state = StopState::pending;
    if (faulted() || (last_ack_.mono && !current(now)))
      state = StopState::fault;
    else if (zero_ack_.mono && stopped_.ready(now.mono)) state = StopState::confirmed;
    return {session_.expected_.goal, session_.expected_.navigator, state,
            zero_ack_.mono, session_.last_.read_at, last_ack_.mono};
  }

  // Keep polling after false to write zeros and observe the stop.
  // The watchdog owns this call. Snapshot must be nonblocking, consume inputs
  // once and include current authorization and sensor evidence. Select *after*
  // acquiring the serial lock. No delayed worker may reuse an earlier command.
  template<class Device, class Snapshot, class Clock>
  bool poll(Device & device, Snapshot snapshot, Clock clock) {
    Command encoded{};
    bool selected = false, nonzero = false, stopping = false;
    // The previous output may remain in effect until this write completes.
    // advance() can replace its command or enter the stopped state.
    const bool was_driving = session_.state() == State::driving;
    const auto previous_command = session_.command_;
    const auto previous_plan_stamp = session_.plan_stamp_;
    const auto previous_field = session_.field_;
    try {
      const bool ok = device.write_guarded([&](uint8_t * bytes) {
        std::memset(bytes, 0, 24);
        if (selected || device.guard_fault.load()) {
          fault(Reason::ack);
          return;
        }
        selected = true;
        if (faulted()) return;
        try {
          auto input = snapshot();
          // Only a completed SDK transaction can vouch for a prior write.
          input.ack = acknowledged_;
          input.ack_at = last_ack_.mono;
          const Time now = clock();
          if (last_ack_.mono && !Session::consistent(now, last_ack_)) {
            fault(Reason::clock);
            return;
          }
          const auto cmd = session_.advance(now, input, revoked_.load());
          if (session_.state() == State::ended) {
            revoke();
            stopping = session_.reason() == Reason::stop;
            if (stopping && zero_ack_.mono && input.sample) observe_stop(*input.sample, now);
            return;
          }
          if (revoked_.load() || device.guard_fault.load()) return;
          encoded = cmd;
          nonzero = cmd.linear || cmd.angular;
          std::memcpy(bytes, &cmd.linear, sizeof(cmd.linear));
          std::memcpy(bytes + 20, &cmd.angular, sizeof(cmd.angular));
        } catch (...) {
          fault(Reason::sensor);  // the outgoing frame was zero-initialized
        }
      });
      const auto completed = clock();
      if (!ok || !selected || device.guard_fault.load()) return fail(device);
      if (faulted()) return nonzero ? fail(device) : false;
      if (last_ack_.mono && !Session::consistent(completed, last_ack_))
        return fail(device, Reason::clock);
      if (last_ack_.mono && completed.mono - last_ack_.mono >= Session::period)
        return fail(device);
      if (nonzero && revoked_.load()) return fail(device, Reason::interlock);
      if (previous_field && !previous_field->current(completed.mono))
        return fail(device, Reason::timeout);
      if (was_driving && !session_.plan_current(completed, previous_plan_stamp))
        return fail(device, Reason::plan);
      if (was_driving && !previous_command.current(completed))
        return fail(device, Reason::timeout);
      if (was_driving && !session_.motion_current(completed))
        return fail(device, Reason::stall);
      if (nonzero ? !session_.output_current(completed) : !session_.observations_current(completed))
        return fail(device, Reason::timeout);
      acknowledged_ = session_.sequence();
      written_ = encoded;
      last_ack_ = completed;
      if (stopping && !zero_ack_.mono) {
        zero_ack_ = completed;
        stopped_.zero_ack(completed.mono);
      }
      return !revoked_.load();
    } catch (...) {
      return fail(device);
    }
  }
};
}  // namespace moveit_guard::continuous
