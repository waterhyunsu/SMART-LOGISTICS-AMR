// Pinned Waffle driver, protocol 2.0, IDs 1 and 2. Read Goal Velocity
// through Present Position in one transaction instead of combining cached
// fields. The legacy syncRead result exposes BOTH actual lengths and IDs.
#pragma once

static RecvInfoFromStatusInst_t wheel_reply;
static bool read_wheel_pair(uint16_t address, uint16_t length, bool *received = nullptr)
{
  // OpenCR reserves space for 253 replies. Keep it off the stack and never
  // trust the previous count or metadata after a partial transaction.
  auto &reply = wheel_reply;
  static_assert(sizeof(reply.xel[0].data) >= 32, "OpenCR response buffer required");
  ParamForSyncReadInst_t query{};
  query.addr = address;
  query.length = length;
  query.id_count = 2;
  query.xel[0].id = 1;
  query.xel[1].id = 2;
  reply.id_count = 0;
  for (unsigned i = 0; i < 2; ++i) reply.xel[i].length = 0;
  const bool success = motor_driver.getDxl().syncRead(query, reply, 10);
  if (received) *received = success;
  if (!success || reply.id_count != 2)
    return false;
  for (unsigned i = 0; i < 2; ++i) {
    const auto &part = reply.xel[i];
    if (part.id != query.xel[i].id || part.error || part.length != query.length)
      return false;
  }
  return true;
}

static bool verify_wheel_torque(bool expected)
{
  return read_wheel_pair(64, 1) && wheel_reply.xel[0].data[0] == expected &&
         wheel_reply.xel[1].data[0] == expected;
}

static bool read_wheel_feedback(WheelReading (&wheels)[2])
{
  if (!read_wheel_pair(104, 32)) return false;
  const auto &reply = wheel_reply;
  // Commit only a complete pair. OpenCR and the control table are little endian.
  for (unsigned i = 0; i < 2; ++i) {
    const auto *data = reply.xel[i].data;
    int16_t current;
    memcpy(&wheels[i].goal, data, 4);
    memcpy(&current, data + 22, 2);             // 126
    memcpy(&wheels[i].velocity, data + 24, 4); // 128
    memcpy(&wheels[i].ticks, data + 28, 4);    // 132
    wheels[i].valid = true;
    control_items.present_current[i] = current;
    control_items.present_velocity[i] = wheels[i].velocity;
    control_items.present_position[i] = wheels[i].ticks;
  }
  return true;
}

#ifdef MOVEIT_BUS_TRIAL
#include "wheel_fault.hpp"
#ifdef MOVEIT_MOTOR_TIMER
static bool timer_start_permitted() {
  return !bus_fault.latched() && !getPushButton() && get_connection_state_with_motors();
}
#endif
#endif

// Verify physical readback immediately, before any lengthy IMU calibration.
// A successful syncWrite alone says nothing about either motor's state.
static inline bool check_wheel_reset(bool initialized)
{
  WheelReading pair[2]{};
  if (initialized && !getPushButton() && verify_wheel_torque(false) &&
      read_wheel_feedback(pair) && !pair[0].goal && !pair[1].goal &&
      !pair[0].velocity && !pair[1].velocity) return true;
  motor_driver.set_torque(false);
#ifndef MOVEIT_MOTOR_TIMER
  motor_driver.control_motors(p_tb3_model_info->wheel_separation, 0, 0, sent_wheel_goal);
#endif
#ifdef MOVEIT_BUS_TRIAL
  fail_wheel_bus(true);
#endif
  return false;
}

// The only torque-on path. It runs once, after calibration. A failed
// startup, a host torque-off, or lost torque cannot initiate a retry.
static bool qualify_wheel_torque()
{
#ifdef MOVEIT_MOTOR_TIMER
  // A previous calibration can take seconds. Recheck the physical pair.
  WheelReading parked[2]{};
  if (!timer_start_permitted() || !verify_wheel_torque(false) || !read_wheel_feedback(parked) ||
      parked[0].goal || parked[1].goal || parked[0].velocity || parked[1].velocity) return false;
  timer_sample_at = millis();
  timer_verified = motor_timer::prepare(motor_driver.getDxl(), wheel_reply,
                                       trial_time, timer_start_permitted);
  if (!wheel_stop_ready()) return false;
#endif
#ifdef MOVEIT_BUS_TRIAL
  if (!wheel_stop_ready() || getPushButton() || bus_fault.latched() ||
      !trial_watchdog(wheel_watchdog::Check::torque_off)) return false;
#endif
  if (!wheel_stop_ready() || getPushButton() ||
      !motor_driver.control_motors(p_tb3_model_info->wheel_separation, 0, 0, sent_wheel_goal) ||
      !verify_wheel_torque(false)) return false;
  WheelStop window{};
  WheelReading pair[2]{};
  const uint32_t first_zero = millis();
  for (unsigned i = 0; i < 4; ++i) {
#ifdef MOVEIT_MOTOR_TIMER
    // The zero write and torque-off read have finished. Sample immediately,
    // then wait between samples so bus latency fits the 100 ms lease.
    if (i != 0) delay(20);
#else
    delay(20);
#endif
    if (!wheel_stop_ready() || getPushButton() || !read_wheel_feedback(pair) ||
        !stationary_window(window, pair[0], pair[1])) return false;
  }
#ifdef MOVEIT_MOTOR_TIMER
  // Reconfirm both timers before the only torque-on transition.
  if (!trial_watchdog(wheel_watchdog::Check::torque_off)) return false;
#endif
  if (!wheel_stop_ready() || getPushButton() || millis() - first_zero >= WHEEL_COMMAND_TIMEOUT_MS ||
      !motor_driver.set_torque(true)) return false;
  const uint32_t started = millis();
#ifdef MOVEIT_BUS_TRIAL
  if (!trial_watchdog(wheel_watchdog::Check::active)) return false;
#endif
  return verify_wheel_torque(true) && read_wheel_feedback(pair) &&
         stationary_window(window, pair[0], pair[1]) && wheel_stop_ready() && !getPushButton() &&
         millis() - started < WHEEL_COMMAND_TIMEOUT_MS;
}

static void begin_wheel_torque(bool reset_ok)
{
  lock_wheels();
#ifdef MOVEIT_BUS_TRIAL
  if (bus_fault.latched()) { service_failed_bus(); return; }
#endif
  wheel_torque_authorized = reset_ok && get_connection_state_with_motors() && qualify_wheel_torque();
  control_items.motor_torque_enable_state = wheel_torque_authorized;
  if (!wheel_torque_authorized) {
    motor_driver.set_torque(false);
    require_wheel_stop_readback();
#ifndef MOVEIT_MOTOR_TIMER
    record_wheel_output(motor_driver.control_motors(
        p_tb3_model_info->wheel_separation, 0, 0, sent_wheel_goal));
#endif
#ifdef MOVEIT_BUS_TRIAL
    fail_wheel_bus(true);
#endif
  }
}
