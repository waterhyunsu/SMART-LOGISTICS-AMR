// Read-only accounting of a stationary ROS capture. Never an arm signal.
// Integers are nanoseconds. Source checks and exact-time joins live upstream.
#include "stream_window.hpp"
#include <iostream>
#include <sstream>
#include <string>

int main() {
  auto scan = moveit_guard::StreamWindow::scan();
  auto pair = moveit_guard::StreamWindow::wheels();
  int64_t prev = 0, prev_wall = 0;
  unsigned scans = 0, pairs = 0, near = 0, gaps = 0, bad_pair = 0;
  bool done = false;
  std::string line;
  while (std::getline(std::cin, line)) {
    std::istringstream in(line);
    char kind;
    int64_t mono, wall, stamp, imu, odom, hits;
    if (done || !(in >> kind >> mono >> wall) || mono <= prev || wall <= prev_wall) return 2;
    prev = mono;
    prev_wall = wall;
    // Report all subsequent readings, but never forget an earlier failure.
    const bool expired = (scans && !scan.current(mono, wall)) ||
                         (pairs && !pair.current(mono, wall));
    bool accepted = true;
    if (kind == 'S') {
      if (!(in >> stamp >> hits) || hits < 0) return 2;
      ++scans;
      if (hits) ++near;
      accepted = scan.advance(mono, wall, stamp);
    } else if (kind == 'P') {
      if (!(in >> stamp >> imu >> odom)) return 2;
      ++pairs;
      if (stamp != imu || stamp != odom) ++bad_pair;
      accepted = pair.advance(mono, wall, stamp);
    } else if (kind == 'E') {
      done = true;
    } else return 2;
    if (!(in >> std::ws).eof()) return 2;
    if (expired || !accepted) ++gaps;
  }
  if (!done || !scans || !pairs || std::cin.bad()) return 2;
  std::cout << R"({"motion_authorized":false,"scans":)" << scans
            << R"(,"near_frames":)" << near << R"(,"paired":)" << pairs
            << R"(,"mismatched":)" << bad_pair << R"(,"timing_fault_rows":)" << gaps
            << "}\n";
  return (gaps || bad_pair || near) ? 1 : 0;
}
