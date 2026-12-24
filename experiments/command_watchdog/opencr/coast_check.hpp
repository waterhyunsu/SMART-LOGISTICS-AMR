// PTY test only. No device calls or changes to the watchdog deadlines.
#pragma once
#include "../continuous/driver_cycle.hpp"

namespace moveit_guard::continuous {
enum class CoastResult {
  pending = 0, fault = 20, confirmed, busy, stale, invalid_ack, late, no_motion
};

template<class Report, class Now, class Pause>
CoastResult check_coast(int64_t final_read, Report report, Now now, Pause pause) {
  // Reuse the old 35 ms tail sleep + ten 1 ms checks as one observation window.
  // No further writes, input replacement or cancellation from this test thread.
  const auto deadline = now() + 45000000;
  auto missing = CoastResult::busy;
  while (now() < deadline) {
    const auto sample = report();
    if (sample) {
      if (sample->state == StopState::fault) return CoastResult::fault;
      if (sample->state == StopState::confirmed) return CoastResult::confirmed;
      if (sample->last_read_at == final_read) {
        if (now() >= deadline) return CoastResult::late;
        if (sample->zero_ack_at <= 0 || sample->zero_ack_at >= final_read ||
            sample->checked_at <= final_read) return CoastResult::invalid_ack;
        return CoastResult::pending;
      }
      missing = CoastResult::stale;
    }
    pause();
  }
  return missing;
}

inline const char * coast_label(CoastResult result) {
  switch (result) {
    case CoastResult::pending: return "pending";
    case CoastResult::fault: return "fault";
    case CoastResult::confirmed: return "unexpected_confirmation";
    case CoastResult::busy: return "report_unavailable";
    case CoastResult::stale: return "final_read_missing";
    case CoastResult::invalid_ack: return "invalid_ack";
    case CoastResult::late: return "late_report";
    case CoastResult::no_motion: return "missing_wheel_motion";
  }
  return "unknown";
}
}  // namespace moveit_guard::continuous
