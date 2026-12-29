// Review candidate for the Waffle ROS 2 core. Include after "control_items".
// All hooks run serially in the board loop. No DXL register grants permission.
#pragma once
#include "wheel_status.hpp"

static bool wheels_armed = false;
static uint32_t active_wheel_event;
static uint32_t linear_at_ms, angular_at_ms, heartbeat_at_ms;
static uint8_t observed_heartbeat;
static const uint32_t WHEEL_COMMAND_TIMEOUT_MS = WheelStatus::timeout_ms;

// A valid reading requires this wheel's complete, healthy response including
// actual goal readback. Neither cached control items nor a successful syncWrite
// qualify. Only the host probe supplies this independent input in the MOCK.
struct WheelReading {
  bool valid;
  int32_t goal, velocity, ticks;
};

struct WheelStop {
  bool linked, linear_zero, angular_zero, sent;
  uint32_t output_at, sample_started, sample_finished;
  int32_t low[2], high[2];
  uint8_t samples;
  uint64_t review;
  uint32_t requested_at, approved_at;
  bool post_approval_zero;
};
static WheelStop stopped;

// Only commit a new pair after the packet has returned and old deadlines
// have been checked. Never renew one axis while waiting for its peer.
struct WheelPacket {
  bool linear, angular;
  uint32_t linear_at, angular_at;
};
static WheelPacket pending_axes;

static void clear_wheel_goals()
{
  memset(goal_velocity_from_cmd, 0, sizeof(goal_velocity_from_cmd));
  memset(goal_velocity, 0, sizeof(goal_velocity));
}

static void lock_wheels()
{
  wheels_armed = false;
  active_wheel_event = 0;
  observed_heartbeat = control_items.heart_beat;
  pending_axes = WheelPacket{};
  stopped = WheelStop{};
  clear_wheel_goals();
}

static bool enforce_wheel_guard(uint32_t now)
{
  // Check old deadlines FIRST, including partial recovery evidence. An input
  // arriving at expiry cannot renew an expired session. millis() wraps.
  const bool changed = control_items.heart_beat != observed_heartbeat;
  observed_heartbeat = control_items.heart_beat;
  if (!get_connection_state_with_ros2_node() || !get_connection_state_with_motors() ||
      control_items.debug_mode ||
      control_items.cmd_vel_linear[1] || control_items.cmd_vel_linear[2] ||
      control_items.cmd_vel_angular[0] || control_items.cmd_vel_angular[1] ||
      ((wheels_armed || stopped.linked) && now - heartbeat_at_ms >= HEARTBEAT_TIMEOUT_MS) ||
      ((wheels_armed || stopped.linear_zero) && now - linear_at_ms >= WHEEL_COMMAND_TIMEOUT_MS) ||
      ((wheels_armed || stopped.angular_zero) && now - angular_at_ms >= WHEEL_COMMAND_TIMEOUT_MS) ||
      (stopped.sent && (now - stopped.output_at >= WHEEL_COMMAND_TIMEOUT_MS ||
                        now - stopped.sample_started >= WHEEL_COMMAND_TIMEOUT_MS ||
                        (wheels_armed && now - stopped.approved_at >= WHEEL_COMMAND_TIMEOUT_MS))) ||
      goal_velocity_from_button[VelocityType::LINEAR] != 0 ||
      goal_velocity_from_button[VelocityType::ANGULAR] != 0 ||
      goal_velocity_from_rc100[VelocityType::LINEAR] != 0 ||
      goal_velocity_from_rc100[VelocityType::ANGULAR] != 0) {
    lock_wheels();
    return false;
  }
  if (!wheels_armed) clear_wheel_goals();
  if (changed) {
    heartbeat_at_ms = now;
    if (!wheels_armed) stopped.linked = true;
  }
  if (stopped.review && now - stopped.requested_at >= WHEEL_COMMAND_TIMEOUT_MS)
    stopped.review = 0;
  return wheels_armed;
}

enum class WheelAxis { Linear, Angular };

static bool accept_axis_write(WheelAxis axis, int32_t value, uint8_t &error)
{
  const bool linear = axis == WheelAxis::Linear;
  const uint32_t now = millis();
  if (!enforce_wheel_guard(now)) {
    if (value != 0) {
      lock_wheels();
      error = DXL_ERR_ACCESS;
      return false;
    }
    if (stopped.linked) {
      if (linear) {
        stopped.linear_zero = true;
        linear_at_ms = now;
      } else {
        stopped.angular_zero = true;
        angular_at_ms = now;
      }
    }
    return true;
  }

  if ((linear ? pending_axes.linear : pending_axes.angular) ||
      (value != 0 && stopped.sent && !stopped.post_approval_zero)) {
    lock_wheels();
    error = DXL_ERR_ACCESS;
    return false;
  }
  if (linear) {
    pending_axes.linear = true;
    pending_axes.linear_at = now;
  } else {
    pending_axes.angular = true;
    pending_axes.angular_at = now;
  }
  return true;
}

// Evaluate the pair after both callbacks: a straight-to-turn transition may
// transiently have two zeros between the linear and angular writes.
static void finish_wheel_packet()
{
  if (!enforce_wheel_guard(millis())) return;
  if (!pending_axes.linear && !pending_axes.angular) return;
  if (!pending_axes.linear || !pending_axes.angular) {
    lock_wheels();
    return;
  }
  linear_at_ms = pending_axes.linear_at;
  angular_at_ms = pending_axes.angular_at;
  pending_axes = WheelPacket{};
  const bool moving = goal_velocity_from_cmd[VelocityType::LINEAR] != 0 ||
                      goal_velocity_from_cmd[VelocityType::ANGULAR] != 0;
  if (stopped.sent) {
    if (moving) stopped = WheelStop{};  // First complete motion starts this leg.
    else if (linear_at_ms != stopped.approved_at && angular_at_ms != stopped.approved_at)
      stopped.post_approval_zero = true;
  } else if (!moving) {
    lock_wheels();  // Ordinary stop also ends the single-use leg.
  }
}

static void record_wheel_output(bool success)
{
  const uint32_t now = millis();
  if (!success) {
    lock_wheels();
    return;
  }
  enforce_wheel_guard(now);
  if (!stopped.linear_zero || !stopped.angular_zero) return;
  // This is a transport result, not a motor acknowledgement.
  if (!stopped.sent) stopped.sample_started = stopped.sample_finished = now;
  stopped.sent = true;
  stopped.output_at = now;
}

static void observe_wheels(uint32_t started, WheelReading left, WheelReading right)
{
  const uint32_t now = millis();
  enforce_wheel_guard(now);
  if (!left.valid || !right.valid || now - started >= WHEEL_COMMAND_TIMEOUT_MS) {
    lock_wheels();
    return;
  }
  if (!stopped.sent) return;
  // Start strictly after the first zero write and the preceding completed read.
  if (now - started >= now - stopped.sample_finished ||
      left.goal || right.goal || left.velocity || right.velocity) {
    lock_wheels();
    return;
  }
  const int32_t ticks[] = {left.ticks, right.ticks};
  for (unsigned i = 0; i < 2; ++i) {
    if (!stopped.samples || ticks[i] < stopped.low[i]) stopped.low[i] = ticks[i];
    if (!stopped.samples || ticks[i] > stopped.high[i]) stopped.high[i] = ticks[i];
    if (int64_t(stopped.high[i]) - stopped.low[i] > 2) {
      lock_wheels();
      return;
    }
  }
  stopped.sample_started = started;
  stopped.sample_finished = now;
  if (stopped.samples < 4) ++stopped.samples;
}

// Local-only review, scoped to this boot and this continuous stop. Each review
// is consumed once. No outstanding approvals may survive a board reset.
static uint64_t request_wheel_review()
{
  static uint64_t last_review;
  const uint32_t now = millis();
  if (enforce_wheel_guard(now) || stopped.samples < 4) return 0;
  if (!stopped.review) {
    if (last_review == UINT32_MAX) return 0;
    stopped.review = ++last_review;
    stopped.requested_at = now;
  }
  return stopped.review;
}

// Call synchronously once for a NEW local approval event after review.
// Never poll a held switch, a command register or a stored remote grant.
static bool approve_wheels_locally(uint64_t review, bool independent_stop_ready)
{
  const uint32_t now = millis();
  if (enforce_wheel_guard(now) || !review || review != stopped.review) return false;
  if (!independent_stop_ready ||
      control_items.cmd_vel_linear[0] != 0 || control_items.cmd_vel_angular[2] != 0) {
    lock_wheels();
    return false;
  }
  stopped.review = 0;
  stopped.approved_at = now;
  active_wheel_event = static_cast<uint32_t>(review);
  wheels_armed = true;
  return true;  // Both goals stay zero. The old motion is never restored.
}

// Publish a copy, never the grant itself. A write to these two table items
// invalidates the current stop and cannot set wheels_armed.
static WheelStatus wheel_status;
static void publish_wheel_status()
{
  if (!enforce_wheel_guard(millis())) {
    wheel_status = {WheelStatus::locked, 0};
    return;
  }
  wheel_status = {!stopped.sent ? WheelStatus::commanded :
      stopped.post_approval_zero ? WheelStatus::ready : WheelStatus::approved,
      active_wheel_event};
}
