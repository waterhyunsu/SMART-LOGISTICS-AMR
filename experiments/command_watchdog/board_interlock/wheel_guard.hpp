// Review candidate for the Waffle ROS 2 core. Include after "control_items".
// All hooks run serially. A register write alone cannot authorize motion.
#pragma once
#include "wheel_status.hpp"

// No physical wiring or polarity has been approved. A board-local adapter
// must supply two live levels. Neither input is a host-writable register.
#ifdef MOVEIT_MOTOR_TIMER
#if !defined(MOVEIT_BUS_TRIAL) || defined(MOVEIT_WHEEL_INPUT_HEADER) || defined(MOVEIT_BUTTON_TRIAL)
#error "Select exactly one source of stop readiness and approval"
#endif
// Verified motor-side communication timeout, not an external power cutoff.
static bool timer_verified;
static uint32_t timer_sample_at;
static bool wheel_stop_ready() {
  return timer_verified && millis() - timer_sample_at < WheelStatus::timeout_ms;
}
static uint32_t wheel_echo_word;
#elif defined(MOVEIT_WHEEL_INPUT_HEADER)
#include MOVEIT_WHEEL_INPUT_HEADER
#else
static bool wheel_stop_ready() { return false; }
#ifndef MOVEIT_BUTTON_TRIAL
static bool wheel_approval_high() { return false; }
#endif
#endif

#ifdef MOVEIT_BUS_TRIAL
static bool ordinary_stop;
#endif
static bool wheels_armed = false;
static uint32_t active_wheel_event;
static uint32_t linear_at_ms, angular_at_ms, heartbeat_at_ms;
static uint8_t observed_heartbeat;
static uint32_t last_feedback_at, last_output_at;
static int32_t sent_wheel_goal[2];
static bool wheel_torque_authorized;
// Survive lock_wheels(). A stop is unconfirmed until a later fresh read
// reports zero goals AND zero speeds after a successful zero transmission.
static bool unconfirmed_stop, zero_transmitted;
static uint32_t zero_transmitted_at;
static const uint32_t WHEEL_COMMAND_TIMEOUT_MS = WheelStatus::timeout_ms;

// A valid reading requires this wheel's complete, healthy response including
// actual goal readback. Neither cached control items nor a successful syncWrite
// qualify. The Waffle adapter validates both motor responses before use.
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
  bool approval_read, post_approval_zero;
#ifdef MOVEIT_MOTOR_TIMER
  bool review_read, review_zero, review_beat, echo_received;
#endif
};
static WheelStop stopped;

#ifdef MOVEIT_BUTTON_TRIAL
#ifndef MOVEIT_BUS_TRIAL
#error "Button trial requires the bus fault guard"
#endif
#include "wheel_buttons.hpp"
static WheelButtons wheel_buttons;

static bool can_review_button() {
  return !wheels_armed && !unconfirmed_stop && stopped.linked && stopped.sent &&
         stopped.samples >= 4 && !control_items.cmd_vel_linear[0] &&
         !control_items.cmd_vel_angular[2];
}
#endif

static uint8_t read_wheel_buttons() {
  const uint8_t bits = getPushButton();
#ifdef MOVEIT_BUTTON_TRIAL
  wheel_buttons.observe(bits);
#endif
  return bits;
}

static bool wheel_button_veto() {
  const auto bits = read_wheel_buttons();
#ifdef MOVEIT_BUTTON_TRIAL
  if (bits == 1 && can_review_button()) return false;
#endif
  return bits != 0;
}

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
#ifdef MOVEIT_BUTTON_TRIAL
  wheel_buttons.reset();
#endif
#ifdef MOVEIT_BUS_TRIAL
  ordinary_stop = false;
#endif
  wheels_armed = false;
  active_wheel_event = 0;
  observed_heartbeat = control_items.heart_beat;
  pending_axes = WheelPacket{};
  stopped = WheelStop{};
#ifdef MOVEIT_MOTOR_TIMER
  wheel_echo_word = 0;
#endif
  clear_wheel_goals();
}

static bool enforce_wheel_guard(uint32_t now)
{
  // Check old deadlines FIRST, including partial recovery evidence. An input
  // arriving at expiry cannot renew an expired session. millis() wraps.
  const bool changed = control_items.heart_beat != observed_heartbeat;
  observed_heartbeat = control_items.heart_beat;
  if (!wheel_torque_authorized || !wheel_stop_ready() || wheel_button_veto() ||
#ifdef MOVEIT_MOTOR_TIMER
      ((wheels_armed || stopped.linked) && now - heartbeat_at_ms >= WHEEL_COMMAND_TIMEOUT_MS) ||
#endif
      (wheels_armed && (now - last_feedback_at >= WHEEL_COMMAND_TIMEOUT_MS ||
                        now - last_output_at >= WHEEL_COMMAND_TIMEOUT_MS)) ||
      !get_connection_state_with_ros2_node() || !get_connection_state_with_motors() ||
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
#ifdef MOVEIT_MOTOR_TIMER
    if (stopped.review_zero) stopped.review_beat = true;
#endif
  }
  if (stopped.review && now - stopped.requested_at >= WHEEL_COMMAND_TIMEOUT_MS) {
#ifdef MOVEIT_MOTOR_TIMER
    lock_wheels();  // An expired request cannot roll into a replacement.
#else
    stopped.review = 0;
#endif
  }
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
#ifdef MOVEIT_MOTOR_TIMER
    if (stopped.review_read) {
      bool &axis_seen = linear ? pending_axes.linear : pending_axes.angular;
      if (axis_seen) { lock_wheels(); error = DXL_ERR_ACCESS; return false; }
      axis_seen = true;
    }
#endif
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
  if (!enforce_wheel_guard(millis())) {
#ifdef MOVEIT_MOTOR_TIMER
    if (pending_axes.linear != pending_axes.angular) lock_wheels();
    if (pending_axes.linear && pending_axes.angular && stopped.review_read)
      stopped.review_zero = true;
    pending_axes = WheelPacket{};
#endif
    return;
  }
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
    else if (stopped.approval_read && linear_at_ms != stopped.approved_at &&
             angular_at_ms != stopped.approved_at)
      stopped.post_approval_zero = true;
  } else if (!moving) {
    lock_wheels();  // Ordinary stop also ends the single-use leg.
#ifdef MOVEIT_BUS_TRIAL
    ordinary_stop = true;
#endif
  }
}

static void require_wheel_stop_readback()
{
  unconfirmed_stop = true;
  zero_transmitted = false;
}

static void record_wheel_output(bool success, bool attempted_motion = false)
{
  const uint32_t now = millis();
  if (attempted_motion) {
    require_wheel_stop_readback();
  } else if (success && unconfirmed_stop && !zero_transmitted) {
    zero_transmitted_at = now;
    zero_transmitted = true;
  }
  if (!success) {
    lock_wheels();
    return;
  }
  enforce_wheel_guard(now);
  last_output_at = now;
  if (!stopped.linear_zero || !stopped.angular_zero) return;
  // This is a transport result, not a motor acknowledgement.
  if (!stopped.sent) stopped.sample_started = stopped.sample_finished = now;
  stopped.sent = true;
  stopped.output_at = now;
}

static bool stationary_window(WheelStop &window, WheelReading left, WheelReading right)
{
  if (left.goal || right.goal || left.velocity || right.velocity) return false;
  const int32_t ticks[] = {left.ticks, right.ticks};
  for (unsigned i = 0; i < 2; ++i) {
    if (!window.samples || ticks[i] < window.low[i]) window.low[i] = ticks[i];
    if (!window.samples || ticks[i] > window.high[i]) window.high[i] = ticks[i];
    if (int64_t(window.high[i]) - window.low[i] > 2) return false;
  }
  if (window.samples < 4) ++window.samples;
  return true;
}

static void observe_wheels(uint32_t started, WheelReading left, WheelReading right)
{
  const uint32_t now = millis();
  enforce_wheel_guard(now);
  // Compare the last completed bus write, even if a newer host packet
  // has already been accepted. Zero is a valid goal for either wheel.
  const bool at_rest = !left.goal && !right.goal && !left.velocity && !right.velocity;
  if (!left.valid || !right.valid || now - started >= WHEEL_COMMAND_TIMEOUT_MS ||
      ((!wheels_armed || stopped.sent) && !at_rest) ||
      (wheels_armed && (left.goal != sent_wheel_goal[0] || right.goal != sent_wheel_goal[1]))) {
    require_wheel_stop_readback();
    lock_wheels();
    return;
  }
  if (unconfirmed_stop && zero_transmitted && at_rest && now - started < now - zero_transmitted_at)
    unconfirmed_stop = false;
  last_feedback_at = started;
  if (!stopped.sent) return;
  // Start strictly after the first zero write and the preceding completed read.
  if (now - started >= now - stopped.sample_finished ||
      !stationary_window(stopped, left, right)) {
    lock_wheels();
    return;
  }
  stopped.sample_started = started;
  stopped.sample_finished = now;
}

// Local-only review, scoped to this boot and this continuous stop. Each review
// is consumed once. No outstanding approvals may survive a board reset.
static uint64_t request_wheel_review()
{
  static uint64_t last_review;
  const uint32_t now = millis();
  if (enforce_wheel_guard(now) || unconfirmed_stop || stopped.samples < 4) return 0;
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
  if (enforce_wheel_guard(now) || unconfirmed_stop || !review || review != stopped.review) return false;
  if (!independent_stop_ready || read_wheel_buttons() ||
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

// Sample after packet processing. A zero that arrived before the approval
// edge belongs to the previous state, even if the handler took several ms.
// Require a released input in this review and a later low-to-high edge.
// A held switch, an expired review and a boot-time high cannot authorize.
static void poll_wheel_review()
{
#ifdef MOVEIT_MOTOR_TIMER
  const uint64_t review = request_wheel_review();
  if (!stopped.echo_received) return;
  stopped.echo_received = false;
  if (!review || !approve_wheels_locally(review, wheel_stop_ready())) lock_wheels();
#elif defined(MOVEIT_BUTTON_TRIAL)
  const uint64_t review = request_wheel_review();
  if (!review || !can_review_button()) {
    wheel_buttons.reset();
    return;
  }
  const uint8_t bits = read_wheel_buttons();
  if (bits > 1) { lock_wheels(); return; }
  if (wheel_buttons.sample(millis(), bits, stopped.sample_started, stopped.requested_at))
    approve_wheels_locally(review, wheel_stop_ready());
#else
  static uint64_t released_review;
  const uint64_t review = request_wheel_review();
  if (!review || !wheel_approval_high()) {
    released_review = review;
    return;
  }
  const bool new_edge = released_review == review;
  released_review = 0;
  if (new_edge && millis() != stopped.requested_at)
    approve_wheels_locally(review, wheel_stop_ready());
#endif
}

// Publish a copy, never the grant itself. A write to these two table items
// invalidates the current stop and cannot set wheels_armed.
static WheelStatus wheel_status;
static bool phase_read;

#ifdef MOVEIT_MOTOR_TIMER
// A CHANGED heartbeat after a fresh zero after the paired read is mandatory.
// Commit only after the packet handler and the reply have both succeeded.
static bool receive_wheel_echo() {
  const uint32_t value = wheel_echo_word;
  wheel_echo_word = 0;
  return port_dxl_slave.take_echo_write(value) && value &&
      !enforce_wheel_guard(millis()) && !unconfirmed_stop &&
      stopped.review == value && stopped.review_read && stopped.review_zero &&
      stopped.review_beat && !stopped.echo_received && stopped.samples >= 4 &&
      wheel_status.phase == WheelStatus::awaiting_echo && wheel_status.event == value &&
      !control_items.cmd_vel_linear[0] && !control_items.cmd_vel_angular[2];
}
#endif

// The host may have read "locked" just before a local edge and still owe
// a zero from that cycle. Wait for BOTH words in the same read transaction.
// The outer packet handler locks on failure, including failed read responses.
static void wheel_status_read(uint16_t item, uint8_t &error, void *)
{
#ifdef MOVEIT_MOTOR_TIMER
  if (!error && !wheels_armed && stopped.review && wheel_status.phase == WheelStatus::awaiting_echo &&
      wheel_status.event == stopped.review) {
    if (item == WheelStatus::phase_addr) phase_read = true;
    if (item == WheelStatus::event_addr && phase_read) stopped.review_read = true;
    return;
  }
#endif
  if (error || !wheels_armed || wheel_status.phase != WheelStatus::approved ||
      wheel_status.event != active_wheel_event) return;
  if (item == WheelStatus::phase_addr) phase_read = true;
  if (item == WheelStatus::event_addr && phase_read) stopped.approval_read = true;
}

static void publish_wheel_status()
{
  phase_read = false;
#ifdef MOVEIT_BUTTON_TRIAL
  // Snapshot 26/27 together with the status, instead of using cached GPIO.
  const uint8_t bits = read_wheel_buttons();
  control_items.push_button[0] = bits & 1;
  control_items.push_button[1] = bits & 2;
  if (bits && (bits != 1 || !can_review_button())) lock_wheels();
#endif
  if (!wheel_stop_ready() || !wheel_torque_authorized) {
    lock_wheels();
    wheel_status = {WheelStatus::inhibited, 0};
    return;
  }
  if (!enforce_wheel_guard(millis())) {
#ifdef MOVEIT_BUTTON_TRIAL
    if (bits == 1 && can_review_button()) {
      wheel_status = {WheelStatus::reviewing, 0};
      return;
    }
#endif
#ifdef MOVEIT_MOTOR_TIMER
    if (stopped.review && !unconfirmed_stop) {
      wheel_status = {WheelStatus::awaiting_echo, static_cast<uint32_t>(stopped.review)};
      return;
    }
#endif
    wheel_status = {unconfirmed_stop ? WheelStatus::stopping : WheelStatus::locked, 0};
    return;
  }
  wheel_status = {!stopped.sent ? WheelStatus::commanded :
      stopped.post_approval_zero ? WheelStatus::ready : WheelStatus::approved,
      active_wheel_event};
}
