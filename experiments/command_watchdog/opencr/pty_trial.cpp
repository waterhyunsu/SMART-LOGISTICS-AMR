// Test executable. Accept only an inherited Linux PTY slave, never a device path.
#include <csignal>
#include <iostream>
#include <unistd.h>
#include "turtlebot3_node/dynamixel_sdk_wrapper.hpp"
#include "bridge.hpp"
#include "coast_check.hpp"

using namespace moveit_guard::continuous;
using namespace std::chrono_literals;
using SDK = robotis::turtlebot3::DynamixelSDKWrapper;
namespace {
volatile std::sig_atomic_t terminate_requested = 0;
void terminate_trial(int) { terminate_requested = 1; }

const Binding sources{Goal{1}, Gid(16, 'v'),
  {Gid(16, 'r'), Gid(16, 'j'), Gid(16, 'i'), Gid(16, 'o')}, Gid(16, 'l'), Gid(16, 'n')};

// Synthetic ROS side only. All hardware data must come from the serial read.
Input observation() {
  Input in;
  in.sources = sources;
  in.publishers = 1;
  in.active = in.unique_sensors = in.watchdog_ok = in.telemetry_ok = true;
  in.interlocks_ok = in.clearance_ok = in.localized = true;
  return in;
}
}  // namespace

int main(int argc, char **argv) {
  if (argc != 3) return 2;
  const char * name = ttyname(std::stoi(argv[1]));
  if (!name || std::string(name).rfind("/dev/pts/", 0) != 0) return 2;
  const std::string mode(argv[2]);
  std::signal(SIGTERM, terminate_trial);
  SDK sdk({name, 200, 1000000, 2.0f});  // waffle_pi.yaml
  const bool tight = mode == "tight_left" || mode == "tight_right";
  const bool wheel_test = tight || mode == "left" || mode == "right";
  const bool interlock_test = mode == "torque" || mode == "button" ||
                              mode == "battery" || mode == "calibration";
  bool interlock_seen = false;
  OpenCrBridge<SDK> bridge(sdk, sources);
  // The duration test needs >1 s of driving. For stop-specific cases
  // allow 6 moving reads, then the zero frame and 19 more reads.
  const int stop_frame = mode == "coast" || mode == "lost_stop" ? 15 : 42;
  for (int n = 0; n < stop_frame + 20; ++n) {
    if (terminate_requested) {
      std::cout << "closing" << std::endl;
      return 0;  // destructor must stop the sole writer
    }
    ReportCheck check;
    auto report = bridge.report(&check);
    if (report && report->state == StopState::fault) {
      std::cerr << "frame " << n << " guard reason " << static_cast<int>(check.reason)
                << " sdk fault " << check.sdk_fault << " report=" << check.failure
                << " ack_age_ns=" << check.ack_age << " read_age_ns=" << check.read_age
                << " wheel_age_ns=" << check.wheel_age << " scan_age_ns=" << check.scan_age
                << " wall_elapsed_ns=" << check.wall_elapsed
                << " clock_skew_ns=" << check.skew << std::endl;
      if (interlock_test && !interlock_seen) return 11;
      // The writer, its idle timer or this very report may be first to
      // observe the stall. The PTY also requires the actual wheel pattern
      // and the stall time window. Reject unrelated SDK/ACK failures.
      if (wheel_test) {
        const bool detected_here = check.reason == Reason::none &&
          std::string(check.failure) == "cycle" && !check.sdk_fault;
        if (check.ack_age >= 100000000 || (!detected_here && check.reason != Reason::watchdog &&
            check.reason != Reason::stall)) return 12;
      }
      std::cout << "fault" << std::endl;
      return 0;
    }
    if (report && report->state == StopState::confirmed) {
      if (report->last_read_at <= report->zero_ack_at || report->zero_ack_at <= 0) return 3;
      std::cout << "confirmed" << std::endl;
      return 0;
    }
    if (sdk.guard_fault && !report) {
      std::this_thread::sleep_for(1ms);
      continue;
    }
    if (n == 14 && mode == "revoke") {
      bridge.revoke();
      if (bridge.healthy()) return 10;
      std::this_thread::sleep_for(35ms);
      continue;
    }
    if (n == 14 && mode == "silence") {
      std::this_thread::sleep_for(300ms);
      continue;
    }
    // End the normal leg with an ordered zero. Asynchronous cancellation
    // during a nonzero write is a distinct (fault) case in driver_cycle_test.
    if (n % 3 == 0) bridge.heartbeat(n / 3);
    if (!sdk.guard_fault) {
      try {
        auto f = bridge.read();
        auto in = observation();
        const auto stamp = f.start.wall;
        in.sample = Sample{f.start.mono, f.millis, stamp, stamp, stamp,
                            f.ticks, f.velocity, 0, 0, 0};
        if (n == 15 && mode == "mismatch") ++in.sample->ticks[1];
        in.scan = Scan{stamp, true, 0};
        if (n == 7 && mode != "reconnect") in.manual = Approval{sources.goal, f.start.mono};
        if (n == stop_frame) in.command = Twist{sources.goal, sources.sender, sources.navigator, stamp};
        if (n < stop_frame && !((mode == "expiry" || mode == "revoke") && n >= 14))
          in.command = Twist{sources.goal, sources.sender, sources.navigator, stamp,
                             n < 9 ? 0. : (tight ? .01 : .02),
                             n < 9 ? 0. : (tight ? (mode == "tight_left" ? .07 : -.07) : .03)};
        // A command in an external submission must never be paired with an
        // earlier wheel sample, even inside its nominal freshness window.
        if (n == 9 && mode == "missing") in.sample.reset();
        if (!bridge.submit(std::move(in))) {
          if (n == 9 && mode == "missing") {
            if (!sdk.guard_fault || bridge.healthy() || bridge.input_overrun()) return 9;
            std::cout << "missing locked" << std::endl;
            return 0;
          }
          std::cerr << "frame " << n << " submit rejected pending="
                    << bridge.input_overrun() << std::endl;
          continue;
        }
        if (!n && mode == "backlog") {
          // Deterministic overload: no worker yet to consume the first input.
          auto duplicate = observation();
          duplicate.sample = Sample{f.start.mono, f.millis, stamp, stamp, stamp,
                                    f.ticks, f.velocity, 0, 0, 0};
          if (bridge.submit(duplicate) || !bridge.input_overrun() ||
              !sdk.guard_fault || bridge.healthy()) return 6;
          if (bridge.submit(duplicate)) return 7;
          try { bridge.start(); } catch (const std::logic_error &) {
            std::cout << "overrun locked" << std::endl;
            return 0;
          }
          return 8;
        }
        if (!n) bridge.start();
        if (mode == "coast" && n == stop_frame + 19) {
          // The zero command has already stopped the session. A second
          // revoke here used to wake the writer just before report().
          const auto outcome = !f.velocity[0] || !f.velocity[1]
            ? CoastResult::no_motion
            : check_coast(f.start.mono, [&] { return bridge.report(); },
                          [] { return board_time().mono; },
                          [] { std::this_thread::sleep_for(1ms); });
          const auto reason = bridge.reason();
          std::cerr << "COAST final=" << coast_label(outcome)
                    << " reason=" << static_cast<int>(reason) << std::endl;
          if (outcome != CoastResult::pending) return static_cast<int>(outcome);
          if (reason != Reason::stop || sdk.guard_fault) return 27;
          return 0;
        }
      } catch (const std::runtime_error &error) {
        if (std::string(error.what()) == "OpenCR interlock") interlock_seen = true;
        std::cerr << "read " << n << " failed: " << error.what() << std::endl;
        if (!sdk.guard_fault || !n) return 4;
      }
    }
    std::this_thread::sleep_for(35ms);
  }
  std::cerr << "trial ended without a final report" << std::endl;
  return 5;
}
