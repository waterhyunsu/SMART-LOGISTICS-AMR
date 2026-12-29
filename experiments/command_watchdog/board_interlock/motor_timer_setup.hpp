// Boot-only XM430-W210 candidate. Include after Dynamixel2Arduino.h.
// The caller owns the bus, confirms zero goals/speeds and latches any failure.
// No retry, rollback, watchdog reset, torque, goal or EEPROM writes.
#pragma once
#include "wheel_watchdog.hpp"

namespace motor_timer {
// Require normal status responses (68) and no queued REG_WRITE (69).
// inspect() checks both IDs, lengths, status errors and all other fields.
inline bool status_ready(const RecvInfoFromStatusInst_t &reply) {
  if (reply.id_count != 2) return false;
  for (unsigned i = 0; i < 2; ++i) {
    const auto &part = reply.xel[i];
    if (part.length != 7 || part.data[4] != 2 || part.data[5]) return false;
  }
  return true;
}

namespace detail {
// Bound both inspections and the intervening write by one deadline. A lost
// monitor must stop the next packet, including reads within inspect().
template<class DXL>
struct Reader {
  DXL &bus;
  uint32_t (*clock_ms)();
  bool (*eligible)();
  uint32_t started, elapsed;

  bool ready() {
    if (!eligible()) return false;
    const uint32_t age = clock_ms() - started;
    if (age < elapsed || age >= WheelStatus::timeout_ms) return false;
    elapsed = age;
    return true;
  }

  bool syncRead(const ParamForSyncReadInst_t &request, RecvInfoFromStatusInst_t &reply,
                uint32_t timeout) {
    if (!ready() || !bus.syncRead(request, reply, timeout) || !ready()) return false;
    return request.addr != 64 || status_ready(reply);
  }
};
}  // namespace detail

template<class DXL>
bool prepare(DXL &bus, RecvInfoFromStatusInst_t &scratch,
             uint32_t (*clock_ms)(), bool (*eligible)()) {
  using wheel_watchdog::Result;
  wheel_watchdog::invalidate();
  if (!clock_ms || !eligible) return false;
  detail::Reader<DXL> reader{bus, clock_ms, eligible, clock_ms(), 0};
  constexpr uint8_t ticks = 5;
  static_assert(ticks * 20U == WheelStatus::timeout_ms, "Review XM430 timeout");
  const auto inspect_off = [&]() {
    // Boot-local, consumed immediately. A torque-off report never authorizes motion.
    return wheel_watchdog::inspect(reader, scratch, clock_ms, 1, ticks,
                                   wheel_watchdog::Check::torque_off);
  };
  const auto before = inspect_off();
  if (before.result == Result::preflight) return reader.ready();
  if (before.result != Result::disabled) return false;

  // One Protocol 2 Sync Write, one RAM byte per ID. Avoid the legacy
  // 253-node write array and the SDK's generic two-byte item descriptor.
  uint8_t value = ticks;
  DYNAMIXEL::XELInfoSyncWrite_t wheels[2] = {{&value, 1}, {&value, 2}};
  DYNAMIXEL::InfoSyncWriteInst_t packet{};
  packet.addr = 98;
  packet.addr_length = 1;
  packet.p_xels = wheels;
  packet.xel_count = 2;
  packet.is_info_changed = true;
  if (!reader.ready() || !bus.syncWrite(&packet) || !reader.ready()) return false;

  // Broadcast has no per-wheel acknowledgement. Verify both from scratch.
  const auto after = inspect_off();
  return after.result == Result::preflight && after.firmware == before.firmware &&
         reader.ready();
}
}  // namespace motor_timer
