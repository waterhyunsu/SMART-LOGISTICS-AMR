// One low-speed manoeuvre per local approval. No dependency on ROS clocks.
// All entry points are serialized by the driver. Times in nanoseconds.
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>

namespace moveit_guard {
struct Time {int64_t mono, wall;};
struct Command {int32_t linear = 0, angular = 0;};  // OpenCR wire units
class Watchdog {
  static constexpr int64_t ms = 1000000;
  enum class State {locked, approved, ready, moving, fault};
  State state_ = State::locked;
  std::string owner_;
  Command command_;
  int zeros_ = 0;
  int64_t last_ = 0, until_ = 0, move_limit_ = 0, approved_at_ = 0;
  int64_t eligible_at_ = 0, start_limit_ = 0;
  Time checked_{};

  void expire(Time t) {
    if (checked_.mono && (t.mono < checked_.mono || t.wall < checked_.wall ||
      std::abs((t.wall-checked_.wall)-(t.mono-checked_.mono)) > 30*ms)) {
      reject();
    }
    checked_ = t;
    if (t.mono >= until_ || (last_ && t.wall-last_ >= 200*ms) ||
      (start_limit_ && t.mono >= start_limit_) ||
      (move_limit_ && t.mono >= move_limit_)) {
      reject();
    }
  }

public:
  void reject() {
    if (state_ != State::fault) state_ = State::locked;
    command_ = {};
    owner_.clear();
    zeros_ = 0;
    last_ = until_ = move_limit_ = approved_at_ = 0;
    eligible_at_ = start_limit_ = 0;
  }
  void fault() {reject(); state_ = State::fault;}
  bool failed() const {return state_ == State::fault;}
  bool moving() const {return state_ == State::moving;}

  bool approve(Time t, int64_t requested) {
    expire(t);
    if (state_ != State::locked || zeros_ < 3 || requested < eligible_at_ ||
        requested > t.mono || t.mono-requested >= 100*ms) return false;
    state_ = State::approved;
    start_limit_ = requested + 750*ms;
    approved_at_ = t.wall;
    return true;
  }

  void receive(Time t, int64_t stamp, const std::string & gid, double v, double w) {
    expire(t);
    if (failed()) return;
    if (gid.empty() || (!owner_.empty() && owner_ != gid) ||
        stamp <= last_ || stamp > t.wall || t.wall-stamp >= 150*ms ||
        !std::isfinite(v) || !std::isfinite(w) || v < 0 || v > 0.03 ||
        std::abs(w) > 0.10 || (v != 0 && w != 0)) {
      reject();
      return;
    }
    owner_ = gid;
    last_ = stamp;
    // Subtract transport age. A queued command cannot buy a new full lease.
    until_ = t.mono + 200*ms - (t.wall-stamp);
    if (v == 0 && w == 0) {
      if (state_ == State::moving) {
        reject();
        return;
      }
      if (zeros_ == 2) eligible_at_ = t.mono;
      zeros_ = std::min(3, zeros_+1);
      if (state_ == State::approved && stamp > approved_at_) state_ = State::ready;
      return;
    }
    if ((state_ != State::ready && state_ != State::moving) ||
        (v != 0 && v < 0.01) || (w != 0 && std::abs(w) < 0.01)) {
      reject();
      return;
    }
    const Command next{static_cast<int32_t>(v*100), static_cast<int32_t>(w*100)};
    if (state_ == State::moving &&
        (next.angular != command_.angular || next.linear != command_.linear)) {
      reject();
      return;
    }
    if (state_ == State::ready) {
      start_limit_ = 0;
      move_limit_ = t.mono + 1000*ms;
    }
    command_ = next;
    state_ = State::moving;
  }

  Command output(Time t) {expire(t); return command_;}
};
}  // namespace moveit_guard
