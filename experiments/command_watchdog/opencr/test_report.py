"""Recheck a good stop after the decision, independent of VM scheduling."""
from pathlib import Path
import subprocess


def test_pending_read_and_decision_expiry(tmp_path):
    source = tmp_path / "report.cpp"
    source.write_text(r"""
#include "bridge.hpp"
#include <cassert>
#include <string_view>
using namespace moveit_guard::continuous;
using moveit_guard::Time;
constexpr int64_t ms = 1000000;

struct Port {
  std::atomic<bool> guard_fault{false};
  Time now{1000*ms, 3000*ms};
  void advance(int64_t dt) { now.mono += dt; now.wall += dt; }
  template<class Select>
  bool write_guarded(Select select) {
    uint8_t packet[24]{};
    select(packet);
    for (auto byte : packet) assert(!byte);
    advance(10*ms);  // ACK comes 10 ms after each decision
    return true;
  }
};

int main() {
  const Binding binding{Goal{1}, Gid(16, 'v'),
    {Gid(16,'r'), Gid(16,'j'), Gid(16,'i'), Gid(16,'o')}, Gid(16,'l'), Gid(16,'n')};
  DriverCycle cycle(binding);
  Port port;
  cycle.revoke();
  // One acknowledged zero, then four newer motionless samples.
  for (int i=0; i<5; ++i) {
    port.advance(30*ms);
    const auto t = port.now;
    Input in;
    in.sources = binding;
    in.publishers = 1;
    in.unique_sensors = in.watchdog_ok = in.telemetry_ok = true;
    in.interlocks_ok = in.clearance_ok = in.localized = true;
    in.board_ok = in.torque_on = in.buttons_clear = true;
    in.voltage_cv = 1200;
    in.scan = Scan{t.wall, true, 0};
    in.sample = Sample{t.mono, static_cast<uint32_t>(t.mono/ms), t.wall, t.wall, t.wall};
    assert(!cycle.poll(port, [&] {return in;}, [&] {return port.now;}));
    assert(!port.guard_fault && cycle.reason() == Reason::stop);
  }
  const auto cached = cycle.stop_report(port.now);
  assert(cached.state == StopState::confirmed);
  ReportCheck check;
  auto inspect = [&](bool read_pending) {
    check.ack_age = port.now.mono - cached.checked_at;
    check.read_age = check.wheel_age = check.scan_age = port.now.mono - cached.last_read_at;
    return detail::review_report(cached, cycle, port.now, read_pending, check).state;
  };
  port.advance(89*ms);
  assert(inspect(false) == StopState::confirmed && !check.failure);
  assert(inspect(true) == StopState::pending && !check.failure);
  port.advance(ms);
  assert(inspect(false) == StopState::fault && check.ack_age == 90*ms);
  assert(check.failure && std::string_view(check.failure) == "cycle");
  assert(inspect(true) == StopState::fault);  // a pending read cannot hide expiry
  port.advance(10*ms);
  assert(inspect(false) == StopState::fault && check.ack_age == 100*ms);
  assert(check.failure && std::string_view(check.failure) == "ack_age");
}
""")
    binary = tmp_path / "report"
    subprocess.run(["g++", "-std=c++17", "-pthread", "-Wall", "-Wextra", "-Werror",
                    "-I", Path(__file__).resolve().parent, source, "-o", binary],
                   check=True)
    subprocess.run([binary], check=True, timeout=5)
