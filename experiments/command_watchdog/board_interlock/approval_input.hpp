// Offline only. This edge detector never grants drive, sets torque or reads GPIO.
// The pinned OpenCR getDipSwitch() returns DIP1 in bit 0, DIP2 in bit 1.
// Both observed raw codes must be supplied after confirming polarity. DIP2
// must remain at its released level. Neither contact proves stop readiness.
#pragma once
#include <stdint.h>

class DipApproval {
public:
  // A human input session, NOT a wheel review. All identities are nonzero.
  // The caller changes the connection and stop epochs on every interruption,
  // even when the link/stop has already recovered at the next sample.
  struct Request {
    uint64_t id = 0, connection = 0, task = 0, stop_epoch = 0;
    uint32_t started_ms = 0;
    bool stationary = false, connected = false, task_active = false;
    bool independent_stop_ready = false;
  };

  explicit DipApproval(int off = -1, int on = -1) : off_(off), on_(on) {}
  DipApproval(const DipApproval &) = delete;
  DipApproval &operator=(const DipApproval &) = delete;

  // One instance per boot. Supply the initial OFF sample when assigning a
  // strictly increasing local request ID, then poll at most 20 ms apart.
  // A true result exists only at a new debounced edge. Never queue or replay
  // it. The board separately manages its own 100 ms review, including fresh
  // zero and feedback checks. This probe never issues or consumes a review.
  bool sample(uint32_t now, const Request &q, int bits) {
    const bool fresh = q.id > active_.id;
    if (fresh) active_ = q;  // Consume even a malformed or unsafe new request.
    if (!q.id || q.id != active_.id || !q.connection || !q.task || !q.stop_epoch ||
        q.connection != active_.connection || q.task != active_.task ||
        q.stop_epoch != active_.stop_epoch || q.started_ms != active_.started_ms ||
        !q.stationary || !q.connected || !q.task_active || !q.independent_stop_ready ||
        now - q.started_ms >= human_wait_ms || off_ < 0 || off_ > 3 ||
        on_ != (off_ ^ 1) || (bits != off_ && bits != on_))
      return reject();

    if (fresh) {
      if (now != q.started_ms || bits != off_) return reject();
      last_ms_ = since_ms_ = now;
      phase_ = Phase::releasing;
      return false;
    }
    if (phase_ == Phase::rejected || now - last_ms_ > max_gap_ms) return reject();
    last_ms_ = now;
    if (phase_ == Phase::releasing) {
      if (bits != off_) return reject();
      if (now - since_ms_ >= stable_ms) phase_ = Phase::released;
    } else if (phase_ == Phase::released) {
      if (bits == on_) {
        since_ms_ = now;
        phase_ = Phase::pressing;
      }
    } else {
      if (bits != on_) return reject();
      if (now - since_ms_ >= stable_ms) {
        phase_ = Phase::rejected;
        return true;
      }
    }
    return false;
  }

private:
  enum class Phase { rejected, releasing, released, pressing };
  Phase phase_ = Phase::rejected;
  Request active_;
  uint32_t last_ms_ = 0, since_ms_ = 0;
  const int off_, on_;
  static constexpr uint32_t stable_ms = 20, max_gap_ms = 20;
  static constexpr uint32_t human_wait_ms = 30000;  // Bench input window only.

  bool reject() {
    phase_ = Phase::rejected;
    return false;
  }
};
