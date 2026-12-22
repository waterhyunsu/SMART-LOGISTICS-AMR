// Single writer, one goal. No device open, torque changes or arm interface.
// Bind to the staged SDK's synchronous write_guarded contract only in a
// separately reviewed build. Default v5 and its one-second limit are unchanged.
#pragma once
#include <atomic>
#include <cstring>
#include "session.hpp"

namespace moveit_guard::continuous {
class DriverCycle {
  Session session_;
  std::atomic<bool> revoked_{false};
  uint64_t acknowledged_ = 0;
  int64_t ack_at_ = 0;

  template<class Device>
  bool fail(Device & device) {
    revoke();
    device.guard_fault.store(true);
    // One best effort stop through the same writer, never assume receipt.
    try {
      device.write_guarded([](uint8_t * bytes) { std::memset(bytes, 0, 24); });
    } catch (...) {}
    return false;
  }

public:
  explicit DriverCycle(Binding binding) : session_(std::move(binding)) {}
  void revoke() { revoked_.store(true); }
  State state() const { return revoked_.load() ? State::ended : session_.state(); }
  Reason reason() const { return session_.reason(); }

  // The watchdog owns this call. Snapshot must be nonblocking, consume inputs
  // once and include current authorization and sensor evidence. Select *after*
  // acquiring the serial lock. No delayed worker may reuse an earlier command.
  template<class Device, class Snapshot, class Clock>
  bool poll(Device & device, Snapshot snapshot, Clock clock) {
    bool selected = false, nonzero = false;
    int64_t selected_at = 0;
    try {
      const bool ok = device.write_guarded([&](uint8_t * bytes) {
        std::memset(bytes, 0, 24);
        if (selected || device.guard_fault.load()) {
          revoke();
          return;
        }
        selected = true;
        if (revoked_.load()) { selected_at = clock().mono; return; }
        try {
          auto input = snapshot();
          // Only a completed SDK transaction can vouch for a prior write.
          input.ack = acknowledged_;
          input.ack_at = ack_at_;
          const Time now = clock();
          selected_at = now.mono;
          const auto cmd = session_.step(now, input);
          if (revoked_.load() || device.guard_fault.load() || session_.state() == State::ended) {
            revoke();
            return;
          }
          nonzero = cmd.linear || cmd.angular;
          std::memcpy(bytes, &cmd.linear, sizeof(cmd.linear));
          std::memcpy(bytes + 20, &cmd.angular, sizeof(cmd.angular));
        } catch (...) {
          revoke();  // the outgoing frame was zero-initialized
        }
      });
      const auto completed = clock();
      if (!ok || !selected || device.guard_fault.load() || completed.mono < selected_at ||
          completed.mono - selected_at >= 100000000 ||
          (nonzero && !session_.output_current(completed))) {
        return fail(device);
      }
      if (revoked_.load()) return nonzero ? fail(device) : false;
      acknowledged_ = session_.sequence();
      ack_at_ = completed.mono;
      return true;
    } catch (...) {
      return fail(device);
    }
  }
};
}  // namespace moveit_guard::continuous
