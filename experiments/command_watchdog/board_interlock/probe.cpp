// Deterministic host-only test. No hardware, transport, firmware or ROS runtime.
#include <cassert>
#include <cstdint>
#include <cstring>

static uint32_t now;
uint32_t millis() { return now; }
enum VelocityType { LINEAR, ANGULAR };
enum MortorLocation { LEFT, RIGHT };  // Spelling from the pinned core.
float goal_velocity[2]{}, goal_velocity_from_cmd[2]{};
float goal_velocity_from_button[2]{}, goal_velocity_from_rc100[2]{};
struct ControlItemVariables {
  uint8_t heart_beat;
  bool debug_mode, is_connect_ros2_node;
  int32_t cmd_vel_linear[3], cmd_vel_angular[3];
  int32_t present_position[2], present_velocity[2], present_current[2];
  bool motor_torque_enable_state;
};
const uint8_t DXL_ERR_ACCESS = 7;
bool motors_connected = true;
bool get_connection_state_with_motors() { return motors_connected; }

#ifdef GUARD_ONLY
static ControlItemVariables control_items;
const uint32_t HEARTBEAT_TIMEOUT_MS = 500;
bool get_connection_state_with_ros2_node() { return control_items.is_connect_ros2_node; }
#include "wheel_guard.hpp"

int main() {
  uint8_t error = 0;
  assert(!accept_axis_write(WheelAxis::Linear, 2, error) && error == DXL_ERR_ACCESS);
  control_items.is_connect_ros2_node = true;
  control_items.heart_beat = 1;
  now = UINT32_MAX - 60;
  assert(accept_axis_write(WheelAxis::Linear, 0, error));
  assert(accept_axis_write(WheelAxis::Angular, 0, error));
  assert(!wheels_armed);
  assert(!request_wheel_review());
  record_wheel_output(true);
  const WheelReading wheel{true, 0, 0, 0};
  for (int i = 0; i < 4; ++i) {
    now += 20;
    observe_wheels(now, wheel, wheel);
    if (i < 3) assert(!request_wheel_review());
  }
  const auto review = request_wheel_review();
  assert(review && approve_wheels_locally(review, true));
  ++now;
  assert(accept_axis_write(WheelAxis::Linear, 0, error));
  assert(accept_axis_write(WheelAxis::Angular, 0, error));
  finish_wheel_packet();
  ++now;
  assert(accept_axis_write(WheelAxis::Linear, 2, error));
  assert(accept_axis_write(WheelAxis::Angular, 0, error));
  goal_velocity[0] = goal_velocity_from_cmd[0] = .02f;
  finish_wheel_packet();
  assert(enforce_wheel_guard(now + 99));
  now += 100;
  assert(!accept_axis_write(WheelAxis::Angular, 3, error));
  assert(!wheels_armed && goal_velocity_from_cmd[0] == 0 && goal_velocity[0] == 0);
  publish_wheel_status();
  assert(wheel_status.phase == WheelStatus::locked && !wheel_status.event);
}
#else
#include <algorithm>
#include <string>

const uint16_t ADDR_CMD_VEL_LINEAR_X = 150, ADDR_CMD_VEL_ANGULAR_Z = 170;
const float min_linear_velocity = -.26f, max_linear_velocity = .26f;
const float min_angular_velocity = -1.82f, max_angular_velocity = 1.82f;
float constrain(float value, float lo, float hi) { return std::max(lo, std::min(value, hi)); }
namespace TurtleBot3Core { void run(); }
struct {
  void showLedStatus(bool) {}
  void updateVoltageCheck(bool) {}
  int getButtonPress(int) { return 0; }
} diagnosis;
void test_motors_with_buttons(int) {}
struct { void getRCdata(float *) {} } controllers;
struct {
  void updateIMU() {}
  void onMelody() {}
  void setLedPattern(float, float) {}
} sensors;
void update_imu(uint32_t) {}
void update_times(uint32_t) {}
void update_gpios(uint32_t) {}
void update_battery_status(uint32_t) {}
void update_analog_sensors(uint32_t) {}
void update_joint_status(uint32_t) {}
struct {
  void (*packet)() = nullptr;
  void processPacket() { if (packet) packet(); }
} dxl_slave;
struct Model { float wheel_separation = .287f; } model;
const Model *p_tb3_model_info = &model;
struct {
  // Failure leaves the preceding control-table values intact.
  bool position_ok = true, velocity_ok = true;
  int32_t position = 0, velocity = 0;
  uint32_t read_delay = 0;
  unsigned position_reads = 0, velocity_reads = 0;
  bool read_present_position(int32_t &left, int32_t &right) {
    ++position_reads;
    if (!position_ok) return false;
    left = position;
    right = -position;
    return true;
  }
  bool read_present_velocity(int32_t &left, int32_t &right) {
    ++velocity_reads;
    now += read_delay;
    read_delay = 0;
    if (!velocity_ok) return false;
    left = velocity;
    right = -velocity;
    return true;
  }
  bool read_present_current(int16_t &left, int16_t &right) {
    left = right = 0;
    return true;
  }
  bool get_torque() { return true; }
  bool deliver = true, fail_once = false, ignore_zero = false;
  uint32_t send_delay = 0;
  unsigned attempts = 0, motion_attempts = 0;
  uint32_t attempted_at = 0;
  bool tried_motion = false, moving = false;
  bool control_motors(float, float linear, float angular) {
    attempted_at = now;
    tried_motion = linear != 0 || angular != 0;
    ++attempts;
    if (tried_motion) ++motion_attempts;
    now += send_delay;
    send_delay = 0;
    const bool success = deliver && !fail_once;
    fail_once = false;
    if (success && (tried_motion || !ignore_zero)) moving = tried_motion;
    return success;
  }
} motor_driver;

#include "upstream.inc"

bool write_axis(uint16_t address, int32_t value) {
  if (address == ADDR_CMD_VEL_LINEAR_X) control_items.cmd_vel_linear[0] = value;
  else control_items.cmd_vel_angular[2] = value;
  uint8_t error = 0;
  dxl_slave_write_callback_func(address, error, nullptr);
  assert(error == 0 || error == DXL_ERR_ACCESS);
  return error == 0;
}
void motion() {
  assert(write_axis(ADDR_CMD_VEL_LINEAR_X, 2));
  assert(write_axis(ADDR_CMD_VEL_ANGULAR_Z, 3));
}
void zero() {
  assert(write_axis(ADDR_CMD_VEL_LINEAR_X, 0));
  assert(write_axis(ADDR_CMD_VEL_ANGULAR_Z, 0));
}
void step(uint32_t time, void (*packet)() = nullptr) {
  now = time;
  dxl_slave.packet = packet;
  TurtleBot3Core::run();
}

#ifdef CANDIDATE
void reject_motion() {
  assert(!write_axis(ADDR_CMD_VEL_LINEAR_X, 2));
  assert(!write_axis(ADDR_CMD_VEL_ANGULAR_Z, 3));
}
void assert_locked() {
  assert(!wheels_armed);
  for (const auto value : goal_velocity_from_cmd) assert(value == 0);
  for (const auto value : goal_velocity) assert(value == 0);
}
#include "rearm_cases.inc"
#ifdef HOST69
#include "host69_cases.inc"
#endif
#endif

int main(int argc, char **argv) {
  assert(argc == 2 || argc == 3);
  const std::string test(argv[1]);
  const uint32_t phase = argc == 3 ? std::stoul(argv[2]) : 0;
  assert(phase < INTERVAL_MS_TO_CONTROL_MOTOR);
  const uint32_t start = test == "wrap" ? UINT32_MAX - 60 : 3;
#ifdef CANDIDATE
#ifdef HOST69
  host69::check(test);
  return 0;
#endif
  const bool rearm_case = test.find("rearm_") == 0;
  if (test != "boot" && !rearm_case) {
    // Qualify the legacy 3 ms traces before rollover, without starting the
    // upstream loop's phase timers. The rearm cases use actual run() calls.
    now = start - 85;
    set_connection_state_with_ros2_node(true);
    control_items.heart_beat = 255;
    zero();
    record_wheel_output(true);
    const WheelReading stopped_wheel{true, 0, 0, 0};
    for (unsigned i = 0; i < 4; ++i) {
      now += 20;
      observe_wheels(now, stopped_wheel, stopped_wheel);
    }
    assert(approve_wheels_locally(request_wheel_review(), true));
  }
#endif
  control_items.heart_beat = 1;
  step(start - 2);
  step(start - 1);
  control_items.heart_beat = 2;
  step(start, zero);
  assert(control_items.is_connect_ros2_node);
#ifdef CANDIDATE
  if (test == "boot") {
    assert_locked();
    // Keep clearing stale goals on every locked loop, even with a healthy link.
    goal_velocity[0] = goal_velocity_from_cmd[1] = .03f;
    step(20);
    assert_locked();
    assert(!motor_driver.tried_motion);
    step(21, reject_motion);
    assert_locked();
    return 0;
  }
  if (rearm_case) {
    check_rearm(test);
    return 0;
  }
  assert(wheels_armed);
#endif
  step(start, motion);
  step(test == "wrap" ? start + 20 : 20 + phase);
  assert(motor_driver.moving && goal_velocity[0] != 0 && goal_velocity[1] != 0);

#ifdef CANDIDATE
  if (test == "expiry_during_read" || test == "read_fault_before_packet") {
    // An unrelated packet handler can stall the loop. If a status read fails
    // or outlasts the command, zero must already have been attempted by then.
    if (test == "expiry_during_read") motor_driver.read_delay = 63;
    else motor_driver.velocity_ok = false;
    step(40, [] {
      assert_locked();
      assert(motor_driver.attempted_at == now && !motor_driver.tried_motion);
      assert(!motor_driver.moving);
      now += 200;
    });
    assert_locked();
    assert(motor_driver.motion_attempts == 1);
    return 0;
  }
  if (test == "expiry_during_send" || test == "before_expiry" ||
      test == "failed_once" || test == "expired_zero_failed") {
    // Last complete motion was at 3ms. Start a new transmission at age 99ms.
    // The mock may accept it even when the write finishes on the deadline.
    motor_driver.send_delay = test == "expiry_during_send" ? 1 :
                              test == "expired_zero_failed" ? 7 : 0;
    motor_driver.fail_once = test == "failed_once";
    motor_driver.ignore_zero = test == "expired_zero_failed";
    step(102);
    assert(motor_driver.motion_attempts == 2);
    if (test == "before_expiry") {
      assert(wheels_armed && motor_driver.moving && motor_driver.attempts == 2);
      return 0;
    }
    assert_locked();
    assert(motor_driver.attempts == 3 && !motor_driver.tried_motion);
    assert(motor_driver.attempted_at == now);
    // A successful return cannot prove either wheel actually accepted a stop.
    assert(motor_driver.moving == (test == "expired_zero_failed"));
    motor_driver.ignore_zero = false;
    step(122, reject_motion);
    assert_locked();
    assert(!motor_driver.moving && motor_driver.motion_attempts == 2);
    return 0;
  }
  if (test == "between_ticks" || test == "between_ticks_partial" ||
      test == "between_ticks_no_link" || test == "between_ticks_bus_fault") {
    if (test == "between_ticks_no_link") motors_connected = false;
    if (test == "between_ticks_bus_fault") motor_driver.deliver = false;
    if (test == "between_ticks_partial") {
      step(21, [] { assert(write_axis(ADDR_CMD_VEL_LINEAR_X, 0)); });
    } else {
      step(21, zero);
    }
    assert_locked();
    if (!motors_connected) {
      assert(motor_driver.attempts == 1 && motor_driver.moving);
      motors_connected = true;
      step(22);
    }
    assert(motor_driver.attempts == 2 && !motor_driver.tried_motion);
    assert(motor_driver.attempted_at == now);
    assert(motor_driver.moving == !motor_driver.deliver);
    for (unsigned t = 23; t < 40; ++t) step(t);
    assert(motor_driver.attempts == 2);  // No tight retry loop on failure.
    motor_driver.deliver = true;
    step(40, reject_motion);
    assert_locked();
    assert(motor_driver.attempts == 3 && !motor_driver.moving);
    return 0;
  }
  if (test == "active_bus_fault") {
    // Error on a fresh nonzero write, without heartbeat or axis expiration.
    motor_driver.deliver = false;
    step(40, motion);
    assert(motor_driver.motion_attempts == 2 && motor_driver.attempts == 3);
    assert(motor_driver.attempted_at == 40 && !motor_driver.tried_motion);
    assert(motor_driver.moving);  // Neither write made it to the mock motor.
    assert_locked();
    step(60, reject_motion);
    assert(motor_driver.attempted_at == 60 && !motor_driver.tried_motion);
    assert(motor_driver.moving);  // Zero requested but still undelivered.
    motor_driver.deliver = true;
    step(80, reject_motion);
    assert(motor_driver.attempted_at == 80 && !motor_driver.tried_motion);
    assert(!motor_driver.moving);
    assert_locked();
    return 0;
  }
  if (test == "healthy") {
    for (uint32_t t = 21; t <= 1020; ++t) {
      if (t % 50 == 0) ++control_items.heart_beat;
      step(t, t % 50 == 0 ? motion : nullptr);
      assert(wheels_armed && motor_driver.moving);
    }
    return 0;
  }
  if (test == "debug" || test == "button" || test == "rc100" || test == "motor_link") {
    if (test == "debug") control_items.debug_mode = true;
    if (test == "button") goal_velocity_from_button[0] = .05f;
    if (test == "rc100") goal_velocity_from_rc100[1] = -.7f;
    if (test == "motor_link") motors_connected = false;
    step(24);
    assert_locked();
    motors_connected = true;
    step(43, reject_motion);
    assert(!motor_driver.tried_motion);
    return 0;
  }
  if (test == "linear_only" || test == "angular_only") {
    if (test == "linear_only") step(53, [] { assert(write_axis(ADDR_CMD_VEL_LINEAR_X, 2)); });
    else step(53, [] { assert(write_axis(ADDR_CMD_VEL_ANGULAR_Z, 3)); });
    assert_locked();
    assert(motor_driver.attempted_at == 53 && !motor_driver.tried_motion);
    step(73, reject_motion);
    assert(!motor_driver.moving);
    return 0;
  }
  if (test == "heartbeat_only" || test == "silence" || test == "wrap" ||
      test == "failed_delivery" || test == "late_loop" || test == "deadline_write") {
    if (test == "heartbeat_only") ++control_items.heart_beat;
    step(start + 99);
    assert(wheels_armed && motor_driver.moving);
    if (test == "failed_delivery") motor_driver.deliver = false;
    if (test == "late_loop") {
      step(900, reject_motion);
      assert(motor_driver.attempted_at == 900 && !motor_driver.moving);
    } else if (test == "deadline_write") {
      // A packet handler crosses the deadline after the run() entry check.
      step(102, [] { ++now; reject_motion(); });
    } else {
      step(start + 100);
    }
    assert_locked();
    step(now + 20);
    assert(!motor_driver.tried_motion);
    assert(motor_driver.moving == (test == "failed_delivery"));
    motor_driver.deliver = true;
    step(now + 20);
    assert(!motor_driver.moving);
    return 0;
  }
#endif

  // Keep both command writes fresh to isolate heartbeat expiry.
  for (uint32_t t = 21 + phase; t <= 502; ++t) {
    step(t, t % 50 == 0 ? motion : nullptr);
  }
  assert(motor_driver.moving);
#ifdef CANDIDATE
  if (test == "deadline_heartbeat") ++control_items.heart_beat;
#endif
  step(503);
#ifdef CANDIDATE
  assert_locked();
  if (test == "phase") {
    assert(!control_items.is_connect_ros2_node);
    const uint32_t next = 503 + (phase + 20 - 3) % 20;
    assert(!motor_driver.moving && motor_driver.attempted_at == 503);
    assert(!motor_driver.tried_motion);
    ++control_items.heart_beat;
    for (uint32_t t = 504; t <= next + 20; ++t) {
      step(t);
      if (t >= 505) assert(control_items.is_connect_ros2_node);
      assert_locked();
      assert(!motor_driver.moving);
      if (t == next || t == next + 20) {
        assert(motor_driver.attempted_at == t && !motor_driver.tried_motion);
      }
    }
    return 0;
  }
#else
  assert(goal_velocity_from_cmd[0] != 0 && goal_velocity_from_cmd[1] != 0);
#endif
  assert(control_items.is_connect_ros2_node == (test == "deadline_heartbeat"));
#ifdef STOCK
  assert(motor_driver.attempted_at == 500 && motor_driver.moving);
#else
  assert(motor_driver.attempted_at == 503 && !motor_driver.moving);
#endif
  step(504);
  if (test != "late") ++control_items.heart_beat;
  step(505);
  assert(control_items.is_connect_ros2_node == (test != "late"));
  step(520);
  assert(motor_driver.attempted_at == 520);
#ifdef STOCK
  assert(control_items.is_connect_ros2_node && motor_driver.moving);
#else
  assert(!motor_driver.moving);
  assert(control_items.cmd_vel_linear[0] == 2 && control_items.cmd_vel_angular[2] == 3);
  if (test == "late") ++control_items.heart_beat;
  step(521, zero);
  assert(control_items.is_connect_ros2_node);
  step(540, reject_motion);
  assert_locked();
  // A cached zero from 520 ms is not a new motor update after reconnect.
  assert(motor_driver.attempted_at == 540 && !motor_driver.tried_motion);
  assert(!motor_driver.moving);
#endif
}
#endif
