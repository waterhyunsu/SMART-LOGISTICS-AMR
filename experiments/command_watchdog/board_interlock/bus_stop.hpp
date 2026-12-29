// Offline, single-owner fault model. Include after Dynamixel2Arduino.h.
// The owner must already have locked wheel_guard and requested the independent
// power cut. Do NOT wait for this diagnostic before cutting power. The model
// does no I/O and cannot stop a stalled MCU or a second bus writer.
#pragma once
#include "wheel_watchdog.hpp"

namespace bus_stop {
enum class Action : uint8_t { none, zero_pair, read_pair };
enum class Wheel : uint8_t { unknown, missing, invalid, residual_goal, moving, zero };
enum class Result : uint8_t {
  idle, pending, send_failed, timeout, unexpected, no_bus, prior_stop_unconfirmed,
  left_unconfirmed, right_unconfirmed, both_unconfirmed, zero_observed
};

// valid means a complete, healthy 104..135 response to this read only.
// Use Reading{} for no reply. Retain the ID of an erroneous reply.
struct Reading {
  uint8_t id;
  bool valid;
  uint32_t started_ms;
  int32_t goal, velocity;
};

class Stop {
  enum class Phase : uint8_t { idle, request, writing, wait_read, reading, silent };
  Phase phase_ = Phase::idle;
  Result result_ = Result::idle;
  Wheel left_ = Wheel::unknown, right_ = Wheel::unknown;
  uint32_t start_ = 0, last_ = 0, sent_ = 0, read_ = 0;
  bool zero_sent_ = false;

  void finish(Result reason) {
    phase_ = Phase::silent;
    result_ = reason;
  }

  // At most one 20 ms control cycle for the entire stop transaction. This
  // is not a new command lease and never extends the guard's 100 ms limit.
  bool in_time(uint32_t now) {
    constexpr uint32_t window = 20;
    static_assert(window <= WheelStatus::timeout_ms, "Stop must not extend the guard");
    if (phase_ == Phase::silent) {
      // A callback after both zeros means the snapshot is no longer reliable.
      if (result_ == Result::zero_observed) stray_packet();
      return false;
    }
    if (phase_ == Phase::idle) { stray_packet(); return false; }
    if (now - start_ >= window || now - start_ < last_ - start_) {
      finish(Result::timeout);
      return false;
    }
    last_ = now;
    return true;
  }

  Wheel classify(const Reading &sample, uint8_t id) const {
    if (!sample.valid) return sample.id ? Wheel::invalid : Wheel::missing;
    if (sample.id != id || sample.started_ms - read_ > last_ - read_)
      return Wheel::invalid;
    if (sample.goal) return Wheel::residual_goal;
    return sample.velocity ? Wheel::moving : Wheel::zero;
  }

public:
  Stop() = default;
  Stop(const Stop &) = delete;
  Stop &operator=(const Stop &) = delete;

  // No reset or approval API. Suppress ALL other traffic (including status
  // reads, retries and register probes) from the instant this latches.
  void trip(uint32_t now) {
    wheel_watchdog::invalidate();
    if (latched()) return;
    start_ = last_ = now;
    phase_ = Phase::request;
    result_ = Result::pending;
  }

  // No second stop transaction after an ordinary zero that was not confirmed.
  void inhibit_after_zero(uint32_t now) {
    if (latched()) return;
    trip(now);
    finish(Result::prior_stop_unconfirmed);
  }

  // Each action may be consumed once, synchronously, with bounded I/O.
  Action next(uint32_t now) {
    if (!latched() || phase_ == Phase::silent || !in_time(now)) return Action::none;
    if (phase_ == Phase::request) {
      phase_ = Phase::writing;
      return Action::zero_pair;
    }
    if (phase_ == Phase::wait_read && now != sent_) {
      read_ = now;
      phase_ = Phase::reading;
      return Action::read_pair;
    }
    return Action::none;
  }

  void sent(uint32_t now, bool success) {
    if (!in_time(now)) return;
    if (phase_ != Phase::writing) { stray_packet(); return; }
    if (!success) { finish(Result::send_failed); return; }
    zero_sent_ = true;  // transport only, not a motor acknowledgement
    sent_ = now;
    phase_ = Phase::wait_read;
  }

  void observe(uint32_t now, Reading left, Reading right) {
    if (!in_time(now)) return;
    if (phase_ != Phase::reading) { stray_packet(); return; }
    left_ = classify(left, 1);
    right_ = classify(right, 2);
    if (left_ == Wheel::missing && right_ == Wheel::missing) finish(Result::no_bus);
    else if (left_ != Wheel::zero && right_ != Wheel::zero) finish(Result::both_unconfirmed);
    else if (left_ != Wheel::zero) finish(Result::left_unconfirmed);
    else if (right_ != Wheel::zero) finish(Result::right_unconfirmed);
    else finish(Result::zero_observed);  // snapshot only, never brake proof
  }

  // Even a diagnostic query can renew the motors' bus watchdog.
  void stray_packet() {
    wheel_watchdog::invalidate();
    left_ = right_ = Wheel::unknown;
    finish(Result::unexpected);
  }

  bool latched() const { return phase_ != Phase::idle; }
  bool cut_required() const { return latched(); }
  bool zero_sent() const { return zero_sent_; }
  Wheel left() const { return left_; }
  Wheel right() const { return right_; }
  Result result() const { return result_; }
};
}  // namespace bus_stop
