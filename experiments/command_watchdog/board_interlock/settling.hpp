// Optional, offline motor-timer build only. No change to emergency stops.
// While an ordinary zero is unconfirmed, allow no writes, diagnostic polls
// or approval. One further regular sample needs a fresh host status read.
#pragma once
#if !defined(MOVEIT_MOTOR_TIMER) || !defined(MOVEIT_BUS_TRIAL)
#error "Settling experiment requires the motor timer build"
#endif

struct Settling {
  bool active, residual, host_read;
  uint32_t beat, linear, angular;

  void begin() {
    if (ordinary_stop && zero_transmitted && unconfirmed_stop) {
      active = true;
      residual = host_read = false;
      beat = heartbeat_at_ms;
      linear = linear_at_ms;
      angular = angular_at_ms;
    }
  }

  bool eligible() {
    const uint32_t now = millis();
    enforce_wheel_guard(now);
    // No deadline may slide on subsequent zeros, heartbeats or diagnostics.
    if (!ordinary_stop || !unconfirmed_stop || !zero_transmitted || wheels_armed ||
        stopped.linked || now - beat >= WHEEL_COMMAND_TIMEOUT_MS ||
        now - linear >= WHEEL_COMMAND_TIMEOUT_MS || now - angular >= WHEEL_COMMAND_TIMEOUT_MS ||
        now - zero_transmitted_at >= WHEEL_COMMAND_TIMEOUT_MS) {
      active = false;
      fail_wheel_bus(true);
      return false;
    }
    return true;
  }

  bool may_read() {
    return eligible() && (!residual || host_read);
  }

  bool defer(uint32_t started, const WheelReading (&pair)[2]) {
    if (!eligible()) return true;
    // Invalid/missing replies, nonzero goals and a second moving sample
    // follow the existing terminal fault path. Never round a speed to zero.
    if (!residual && started != zero_transmitted_at && pair[0].valid && pair[1].valid &&
        !pair[0].goal && !pair[1].goal && (pair[0].velocity || pair[1].velocity)) {
      residual = true;
      return true;
    }
    if (started == zero_transmitted_at && !pair[0].goal && !pair[1].goal &&
        !pair[0].velocity && !pair[1].velocity) return true;
    active = false;
    return false;
  }
};
static Settling settling;

static void settling_read(uint16_t item, uint8_t &error, void *context) {
  wheel_status_read(item, error, context);
  // phase_read is cleared at each publish. Only a paired read of the
  // stopping status qualifies. A failed USB reply clears ordinary_stop.
  if (!settling.active || !settling.residual || error ||
      wheel_status.phase != WheelStatus::stopping || wheel_status.event) return;
  if (item == WheelStatus::phase_addr) phase_read = true;
  if (item == WheelStatus::event_addr && phase_read) settling.host_read = true;
}
