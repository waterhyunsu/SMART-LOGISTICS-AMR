// Candidate readback shared by the Waffle probe (C++11) and #69 (C++17).
// Two little-endian words in the unused gap of this pinned Waffle table.
// This telemetry is never an input to the board's authorization decision.
#pragma once
#include <stdint.h>

struct WheelStatus {
  static constexpr uint16_t phase_addr = 112, event_addr = 116, echo_addr = 144;
  static constexpr uint32_t timeout_ms = 100;
  enum : uint32_t {
    locked = 0x4d570200,  // MW, protocol 2, phase 0
    approved,             // Independent local grant, still awaiting a new zero
    ready,                // Both axes of a post-grant zero received together
    commanded,            // Nonzero accepted, not proof of physical motion
    inhibited,            // Missing independent stop input. Cannot arm.
    stopping,             // Disarmed, pending fresh zero goal readback from both motors.
    reviewing,            // SW1 held while locked, no approval or motion.
    awaiting_echo         // Locked. Only the owner of an approved zero stream may reply.
  };
  uint32_t phase, event;
};
