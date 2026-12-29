// Review candidate for the Waffle ROS 2 core. Include after "control_items".
// No board unlock exists. Only the host probe injects an initial approval.
#pragma once

static bool wheels_armed = false;
static uint32_t linear_at_ms, angular_at_ms, heartbeat_at_ms;
static uint8_t observed_heartbeat;
static const uint32_t WHEEL_COMMAND_TIMEOUT_MS = 100;

static bool enforce_wheel_guard(uint32_t now)
{
  // Test the old deadlines FIRST. Even the first packet after a loop stall
  // must not renew an expired session. Unsigned subtraction handles millis wrap.
  if (!get_connection_state_with_ros2_node() || !get_connection_state_with_motors() ||
      control_items.debug_mode || now - heartbeat_at_ms >= HEARTBEAT_TIMEOUT_MS ||
      now - linear_at_ms >= WHEEL_COMMAND_TIMEOUT_MS ||
      now - angular_at_ms >= WHEEL_COMMAND_TIMEOUT_MS ||
      goal_velocity_from_button[VelocityType::LINEAR] != 0 ||
      goal_velocity_from_button[VelocityType::ANGULAR] != 0 ||
      goal_velocity_from_rc100[VelocityType::LINEAR] != 0 ||
      goal_velocity_from_rc100[VelocityType::ANGULAR] != 0) {
    wheels_armed = false;
  }
  if (control_items.heart_beat != observed_heartbeat) {
    observed_heartbeat = control_items.heart_beat;
    heartbeat_at_ms = now;
  }
  if (!wheels_armed) {
    memset(goal_velocity_from_cmd, 0, sizeof(goal_velocity_from_cmd));
    memset(goal_velocity, 0, sizeof(goal_velocity));
  }
  return wheels_armed;
}

static bool accept_axis_write(uint32_t &written_at_ms, int32_t value, uint8_t &error)
{
  const uint32_t now = millis();
  if (!enforce_wheel_guard(now) && value != 0) {
    error = DXL_ERR_ACCESS;
    return false;
  }
  // Accept zero without granting or resuming motion. Do not rewrite the
  // host-visible registers to claim that a stop was sent or acknowledged.
  written_at_ms = now;
  return true;
}
