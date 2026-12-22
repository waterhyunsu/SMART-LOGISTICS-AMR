// Sample time constraints shared by the read-only field observer and PTY model.
// No ros graph, serial port, approvals or command output.
#pragma once
#include <cstdint>

namespace moveit_guard {
class StreamWindow {
  static constexpr int64_t ms = 1000000;
  int64_t age_, stamp_ = 0, received_ = 0;

  bool fresh(int64_t now, int64_t then) const {
    return then > 0 && then <= now && now - then < age_;
  }
public:
  explicit StreamWindow(int64_t age) : age_(age) {}
  static StreamWindow scan() { return StreamWindow(500*ms); }
  static StreamWindow wheels() { return StreamWindow(180*ms); }
  bool current(int64_t mono, int64_t wall) const {
    return fresh(mono, received_) && fresh(wall, stamp_);
  }
  // Check the previous deadline first. A new sample cannot repair a gap.
  bool advance(int64_t mono, int64_t wall, int64_t stamp) {
    if (mono <= received_ || stamp <= stamp_ || !fresh(wall, stamp) ||
        (received_ && !current(mono, wall))) return false;
    received_ = mono;
    stamp_ = stamp;
    return true;
  }
};
}  // namespace moveit_guard
