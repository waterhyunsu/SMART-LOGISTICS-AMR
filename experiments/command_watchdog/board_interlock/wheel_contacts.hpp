// Optional dry-contact adapter for a reviewed wiring plan. No pin is selected
// in the default firmware. A separate device must perform the actual cutoff.
// Both inputs return HIGH on an open contact. No write path from the host.
#pragma once
#if !defined(MOVEIT_MONITOR_PIN) || !defined(MOVEIT_APPROVAL_PIN)
#error "missing contact pins"
#endif
static_assert(MOVEIT_MONITOR_PIN >= 2 && MOVEIT_MONITOR_PIN <= 9 &&
              MOVEIT_APPROVAL_PIN >= 2 && MOVEIT_APPROVAL_PIN <= 9 &&
              MOVEIT_MONITOR_PIN != MOVEIT_APPROVAL_PIN, "invalid contact pins");

static bool wheel_contact_closed(uint8_t pin)
{
  static bool initialized;
  if (!initialized) {
    pinMode(MOVEIT_MONITOR_PIN, INPUT_PULLUP);
    pinMode(MOVEIT_APPROVAL_PIN, INPUT_PULLUP);
    initialized = true;
  }
  return digitalRead(pin) == LOW;
}
static bool wheel_stop_ready() { return wheel_contact_closed(MOVEIT_MONITOR_PIN); }
// Logical asserted level. Edge detection is owned by the wheel guard.
static bool wheel_approval_high() { return wheel_contact_closed(MOVEIT_APPROVAL_PIN); }
