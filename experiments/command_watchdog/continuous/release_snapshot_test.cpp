// Deterministic clock, no threads or device access.
#include "local_link.hpp"
#include <cassert>
using namespace moveit_guard::continuous;

struct Snapshot {
  int attempts = 0;
  int busy;
  StopState state;
  std::optional<Receipt> receipt() {
    if (++attempts <= busy) return std::nullopt;
    Receipt r{};
    r.stop.state = state;
    return r;
  }
};

int main() {
  int64_t t = 1000000000;
  auto now = [&] {return t;};
  auto pump = [&] {t+=1000000; return true;};
  auto completed=t;
  assert(board_interval(completed,t,now,pump) && t-completed==20000000);
  assert(board_interval(completed,t,now,[]{return false;})); // already due
  assert(!board_interval(0,t,now,pump));
  assert(!board_interval(t+1,t,now,pump));
  completed=t;
  assert(!board_interval(completed,t,now,[&]{return pump() && t-completed<3000000;}));
  assert(t-completed==3000000); // queued revoke interrupts before the next read
  assert(board_interval(completed,t,now,pump) && t-completed==20000000);
  assert(!board_interval(t,t,now,[&]{t+=50000000; return true;}));
  assert(!board_interval(t,t,now,[&]{--t; return true;}));
  auto wait = [&] {t += 250000;};
  Snapshot available{0, 1, StopState::confirmed};
  assert(release_snapshot(available, t, now, wait)->stop.state == StopState::confirmed);
  assert(available.attempts == 2);
  Snapshot denied{0, 0, StopState::fault};
  assert(release_snapshot(denied, t, now, wait)->stop.state == StopState::fault);
  assert(denied.attempts == 1);
  Snapshot stale{0, 1, StopState::confirmed};
  assert(!release_snapshot(stale, t - 179750000, now, wait));
  Snapshot busy{0, 100, StopState::confirmed};
  auto start = t;
  assert(!release_snapshot(busy, t, now, wait));
  assert(t - start == 5000000);
  Snapshot late{0, 1, StopState::confirmed};
  assert(!release_snapshot(late, t, now, [&] {t += 6000000;}));
}
