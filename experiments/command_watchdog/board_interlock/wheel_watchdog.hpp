// Offline diagnostic with a caller-owned legacy DXL syncRead scratch buffer.
// Include after Dynamixel2Arduino.h. No writes, reset, approval or torque control.
// Reads themselves keep a live motor bus watchdog alive: never poll this in
// parallel with a silence test. A matching snapshot is not a brake test.
#pragma once
#include <stdint.h>
#include "wheel_status.hpp"

namespace wheel_watchdog {
enum class Check : uint8_t { active, torque_off };
enum class Result : uint8_t {
  invalid, late, response, identity, firmware, mode, torque, health,
  asymmetric, disabled, tripped, unexpected_timeout, matched, startup, preflight
};

// One Waffle drive bus. Call from a single owner only, never an ISR.
namespace detail {
inline uint64_t &generation() {
  static uint64_t latest = 0;
  return latest;
}
}

// Invalidate copies immediately on power change, lost feedback or reconnect,
// even if the MCU never reset. Each inspection also invalidates before I/O.
inline void invalidate() { ++detail::generation(); }

struct Report {
  Result result = Result::invalid;
  uint64_t generation = 0;
  uint32_t boot_id = 0;
  uint32_t started_ms = 0;
  uint32_t finished_ms = 0;
  uint8_t firmware = 0;
  uint8_t ticks = 0;

  // Never persist across boots. A torque-off preflight is configuration only.
  bool fresh(uint32_t now_ms, uint32_t boot) const {
    const uint32_t age = now_ms - started_ms;
    return result == Result::matched && boot && boot_id == boot &&
           generation && generation == detail::generation() &&
           age >= finished_ms - started_ms && age < uint32_t(ticks) * 20U;
  }
};

// Only Waffle Pi XM430-W210, protocol 2.0, IDs 1 and 2. The caller supplies
// the expected timeout, capped at the project's existing 100 ms ceiling.
// Mixed firmware revisions require a separate compatibility review.
template<class DXL>
Report inspect(DXL &bus, RecvInfoFromStatusInst_t &scratch,
               uint32_t (*clock_ms)(), uint32_t boot, unsigned expected_ticks,
               Check check = Check::active)
{
  invalidate();
  Report out;
  out.generation = detail::generation();
  if (check != Check::active && check != Check::torque_off) return out;
  if (!boot || !clock_ms || !expected_ticks || expected_ticks > WheelStatus::timeout_ms / 20U)
    return out;
  out.boot_id = boot;
  out.started_ms = out.finished_ms = clock_ms();
  const uint32_t limit = expected_ticks * 20U;
  ParamForSyncReadInst_t request{};
  request.id_count = 2;
  request.xel[0].id = 1;
  request.xel[1].id = 2;
  const auto read_pair = [&](uint16_t addr, uint16_t length) -> bool {
    static_assert(sizeof(scratch.xel[0].data) >= 12, "Requires the OpenCR receive buffer");
    request.addr = addr;
    request.length = length;
    scratch.id_count = 0;
    for (unsigned i = 0; i < 2; ++i) {
      scratch.xel[i].length = 0;
      scratch.xel[i].error = 0xff;
      scratch.xel[i].id = 0;
    }
    const bool success = bus.syncRead(request, scratch, 10);
    const uint32_t now = clock_ms();
    if (now - out.started_ms >= limit ||
        now - out.started_ms < out.finished_ms - out.started_ms) {
      out.result = Result::late;
      return false;
    }
    out.finished_ms = now;
    out.result = Result::response;
    if (!success || scratch.id_count != 2) return false;
    for (unsigned i = 0; i < 2; ++i) {
      const auto &part = scratch.xel[i];
      if (part.id != i + 1 || part.length != length || part.error) return false;
    }
    return true;
  };
  if (!read_pair(0, 12)) return out;
  for (unsigned i = 0; i < 2; ++i) {
    const auto *m = scratch.xel[i].data;
    const uint16_t model = m[0] | (uint16_t(m[1]) << 8);
    if (model != 1030 || m[7] != i + 1) { out.result = Result::identity; return out; }
    if (m[6] < 38 || m[6] == 0xff) { out.result = Result::firmware; return out; }
    if (i && m[6] != out.firmware) { out.result = Result::asymmetric; return out; }
    out.firmware = m[6];
    // Only velocity mode. Reject automatic torque on a goal update.
    if (m[11] != 1 || (m[10] & 8)) { out.result = Result::mode; return out; }
  }
  if (out.firmware >= 45) {
    // XM430 Startup Configuration: bit 0 torque-on, bit 1 RAM restore.
    // All remaining bits are reserved and must be zero too.
    if (!read_pair(60, 1)) return out;
    if (scratch.xel[0].data[0] || scratch.xel[1].data[0]) {
      out.result = Result::startup;
      return out;
    }
  }
  if (!read_pair(64, 7)) return out;
  const uint8_t expected_torque = check == Check::active ? 1 : 0;
  for (unsigned i = 0; i < 2; ++i) {
    const auto *d = scratch.xel[i].data;
    if (d[0] != expected_torque) { out.result = Result::torque; return out; }
    if (d[6]) { out.result = Result::health; return out; }
  }
  // XM430 e-Manual specifies ONE byte. The pinned library's generic
  // BUS_WATCHDOG descriptor uses two, so do not use the item accessor.
  if (!read_pair(98, 1)) return out;
  out.ticks = scratch.xel[0].data[0];
  if (out.ticks != scratch.xel[1].data[0]) out.result = Result::asymmetric;
  else if (!out.ticks) out.result = Result::disabled;
  else if (out.ticks == 0xff) out.result = Result::tripped;
  else if (out.ticks != expected_ticks) out.result = Result::unexpected_timeout;
  else out.result = check == Check::active ? Result::matched : Result::preflight;
  return out;
}
}  // namespace wheel_watchdog
