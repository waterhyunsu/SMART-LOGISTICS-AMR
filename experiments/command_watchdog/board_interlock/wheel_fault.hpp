// Both trials and the timer build stop motor traffic on terminal fault.
// Motor-side communication timeout is distinct from physical power removal.
#pragma once
#include "bus_stop.hpp"
#include "fault_bus.hpp"
#ifdef MOVEIT_MOTOR_TIMER
#include "motor_timer_setup.hpp"
#endif

static bus_stop::Stop bus_fault;
static fault_bus::Silence bus_closed;
// Never allow a diagnostic to refresh the bus after a motion deadline.
// A change during one SDK call forbids even starting the next query.
struct TrialReader {
  const bool active;
  bool eligible() const {
    return !bus_fault.latched() && wheel_stop_ready() && !wheel_button_veto() &&
        (!active || enforce_wheel_guard(millis()));
  }
  bool syncRead(ParamForSyncReadInst_t &query, RecvInfoFromStatusInst_t &reply, uint32_t timeout) {
    if (!eligible() || !motor_driver.getDxl().syncRead(query, reply, timeout) || !eligible())
      return false;
#ifdef MOVEIT_MOTOR_TIMER
    if (query.addr == 64 && !motor_timer::status_ready(reply)) return false;
#endif
    return true;
  }
};
static uint32_t trial_time() { return millis(); }

static bool trial_watchdog(wheel_watchdog::Check check)
{
  // Reports are consumed synchronously in this boot, never cached or exported.
  TrialReader reader{wheels_armed};
  const auto report = wheel_watchdog::inspect(reader, wheel_reply,
      trial_time, 1, WheelStatus::timeout_ms / 20U, check);
  const bool ok = check == wheel_watchdog::Check::torque_off ?
      report.result == wheel_watchdog::Result::preflight : report.fresh(millis(), 1);
#ifdef MOVEIT_MOTOR_TIMER
  timer_verified = ok;
  if (ok) timer_sample_at = report.started_ms;
#endif
  return ok;
}

// Terminal fault. Revoke before any I/O. The owner of the independent cut must
// act even if this processor or the motor driver stops responding. One attempt
// at zero, at most one later observation. Even reads refresh the wheel timers.
static void service_failed_bus()
{
#ifdef MOVEIT_MOTOR_TIMER
  timer_verified = false;
#endif
  wheel_torque_authorized = false;
  lock_wheels();
  require_wheel_stop_readback();
  set_connection_state_with_motors(false);
  control_items.is_connect_motors = false;
  control_items.motor_torque_enable_state = false;
  if (bus_closed.latched()) {
    if (!bus_closed.trip(motor_driver.getDxl())) bus_fault.stray_packet();
    return;
  }
  const auto action = bus_fault.next(millis());
  if (action == bus_stop::Action::zero_pair) {
    const bool ok = motor_driver.control_motors(
        p_tb3_model_info->wheel_separation, 0, 0, sent_wheel_goal);
    bus_fault.sent(millis(), ok);
  } else if (action == bus_stop::Action::read_pair) {
    const uint32_t started = millis();
    bool received = false;
    read_wheel_pair(104, 32, &received);
    const auto response = [&](uint8_t id) -> bus_stop::Reading {
      if (!wheel_reply.id_count) return {};
      bus_stop::Reading out{};
      if (wheel_reply.id_count > 2) return {id, false, started, 0, 0};
      for (uint8_t i = 0; i < wheel_reply.id_count; ++i) {
        const auto &r = wheel_reply.xel[i];
        if (r.id != id) continue;
        if (out.id || !received || r.length != 32 || r.error)
          return {id, false, started, 0, 0};
        out = {id, true, started, 0, 0};
        memcpy(&out.goal, r.data, 4);
        memcpy(&out.velocity, r.data + 24, 4);
      }
      return out;
    };
    bus_fault.observe(millis(), response(1), response(2));
  }
  if (bus_fault.result() != bus_stop::Result::pending &&
      !bus_closed.trip(motor_driver.getDxl())) bus_fault.stray_packet();
}

static void fail_wheel_bus(bool zero_already_attempted = false)
{
  if (!bus_fault.latched()) {
    // A loop stall may expire the timer between an ordinary zero and its
    // first feedback. Even a retry or a read would refresh the motor timers.
    if (zero_already_attempted || (unconfirmed_stop && zero_transmitted))
      bus_fault.inhibit_after_zero(millis());
    else bus_fault.trip(millis());
  }
  service_failed_bus();
}
