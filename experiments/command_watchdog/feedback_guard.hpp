// Feedback constraints for the one-shot Waffle Pi trial. Serialized by DriverGuard.
#pragma once
#include <array>
#include <cstdint>
#include <string>
#include "watchdog.hpp"

namespace moveit_guard {
struct FeedbackTiming {
  const char * reason = nullptr;
  int64_t board_delta_ms = 0, host_delta_ns = 0;
};

constexpr FeedbackTiming classify_feedback(uint32_t previous_ms, uint32_t board_ms,
                                            int64_t previous_ns, int64_t host_ns) {
  if (!previous_ns) return {};  // First sample establishes both baselines.
  const auto board = static_cast<int64_t>(board_ms) - previous_ms;
  const auto host = host_ns - previous_ns;
  const char * reason = nullptr;
  if (board == 0) reason = "board_duplicate";
  else if (board < 0) reason = "board_backward";
  else if (board >= 180) reason = host >= 180000000 ? "board_and_host_gap" : "board_gap";
  else if (host == 0) reason = "host_duplicate";
  else if (host < 0) reason = "host_backward";
  else if (host >= 180000000) reason = "host_gap";
  return {reason, board, host};
}

class StopEvidence {
  int64_t stopped_at_ = 0;
  int64_t eligible_at_ = 0;
  int samples_ = 0;
  std::array<int32_t, 2> low_{}, high_{};

public:
  void motion() { *this = {}; }
  void zero_ack(int64_t now) {
    // Repeated keep-alive zeros must not restart the dwell.
    if (!stopped_at_) stopped_at_ = now;
  }
  bool wheels(int64_t read_started, int64_t now, bool stationary,
              const std::array<int32_t, 2> & ticks) {
    if (!stopped_at_ || read_started <= stopped_at_) return false;
    // Same two-tick peak-to-peak bound as the yaw corrector. Compare the
    // entire dwell, not only adjacent samples, so slow creep cannot pass.
    if (!samples_) low_ = high_ = ticks;
    for (size_t i = 0; i < ticks.size(); ++i) {
      low_[i] = std::min(low_[i], ticks[i]);
      high_[i] = std::max(high_[i], ticks[i]);
      if (static_cast<int64_t>(high_[i]) - low_[i] > 2) stationary = false;
    }
    if (!stationary) {
      samples_ = 0;
      eligible_at_ = 0;
    } else if (samples_ < 4 && ++samples_ == 4) {
      eligible_at_ = now;
    }
    return stationary;
  }
  bool ready(int64_t requested) const {
    return eligible_at_ && requested >= eligible_at_;
  }
};

class Telemetry {
  static constexpr int64_t lifetime = 250000000;
  static constexpr int64_t startup = 5000000000;
  struct Sample {
    int64_t stamp = 0;
    unsigned received = 0;
  };
  // The driver produces a pair of raw messages every 50 ms. Both ROS
  // callbacks must refer to that same sample, in either arrival order.
  std::array<Sample, 8> samples_{};
  size_t next_ = 0;
  std::array<int64_t, 2> last_{};
  int64_t started_, graph_at_ = 0, ready_at_ = 0, until_ = 0, paired_ = 0;

public:
  enum Source { raw, joints, corrected, odom, count };
  using Sources = std::array<std::string, count>;

private:
  Sources owners_{};
  bool bind(Source source, const std::string & gid) {
    auto & owner = owners_[source];
    if (gid.find_first_not_of(char(0)) == std::string::npos ||
        (!owner.empty() && gid != owner)) return false;
    owner = gid;
    return true;
  }

public:
  explicit Telemetry(int64_t start) : started_(start) {}
  void produced(int64_t stamp) {
    samples_[next_] = {stamp, 0};
    next_ = (next_ + 1) % samples_.size();
  }
  bool expired(Time t) const {
    return (!ready_at_ && t.mono - started_ >= startup) ||
           (graph_at_ && t.mono - graph_at_ >= lifetime) ||
           (until_ && (t.mono >= until_ || t.wall < paired_ || t.wall - paired_ >= lifetime));
  }
  bool graph(Time t, const Sources & sources) {
    if (expired(t)) return false;
    bool complete = true;
    for (unsigned i = 0; i < count; ++i) {
      if (sources[i].empty()) {
        if (graph_at_) return false;
        complete = false;
      } else if (!bind(static_cast<Source>(i), sources[i])) {
        return false;
      }
    }
    if (complete) graph_at_ = t.mono;
    if (graph_at_ && until_ && !ready_at_) ready_at_ = t.mono;
    return true;
  }
  bool receive(Time t, Source source, int64_t stamp, const std::string & gid) {
    if (expired(t) || (source != corrected && source != odom) ||
        stamp <= last_[source - corrected] || stamp > t.wall || t.wall - stamp >= lifetime ||
        !bind(source, gid)) return false;
    last_[source - corrected] = stamp;
    for (auto & sample : samples_) {
      if (sample.stamp != stamp) continue;
      sample.received |= 1u << (source - corrected);
      if (sample.received == 3) {
        paired_ = stamp;
        until_ = t.mono + lifetime - (t.wall - stamp);
        if (graph_at_ && !ready_at_) ready_at_ = t.mono;
      }
      return true;
    }
    return false;
  }
  bool ready(Time t, int64_t requested) const {
    return ready_at_ && requested >= ready_at_ && !expired(t);
  }
};
}  // namespace moveit_guard
