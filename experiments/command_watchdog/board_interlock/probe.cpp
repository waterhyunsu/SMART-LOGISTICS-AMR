// Deterministic host-only test. No hardware, transport, firmware or ROS runtime.
#include <cassert>
#include <cstdint>
#include <cstring>

static uint32_t now;
uint32_t millis() { return now; }
enum VelocityType { LINEAR, ANGULAR };
float goal_velocity[2]{}, goal_velocity_from_cmd[2]{};
float goal_velocity_from_button[2]{}, goal_velocity_from_rc100[2]{};
struct ControlItemVariables {
  uint8_t heart_beat;
  bool debug_mode, is_connect_ros2_node;
  int32_t cmd_vel_linear[3], cmd_vel_angular[3];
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
  assert(!accept_axis_write(linear_at_ms, 2, error) && error == DXL_ERR_ACCESS);
  control_items.is_connect_ros2_node = true;
  control_items.heart_beat = 1;
  now = UINT32_MAX - 60;
  assert(accept_axis_write(linear_at_ms, 0, error));
  assert(accept_axis_write(angular_at_ms, 0, error));
  assert(!wheels_armed);
  wheels_armed = true;  // Inject initial permission only in this host test.
  goal_velocity[0] = goal_velocity_from_cmd[0] = .02f;
  assert(enforce_wheel_guard(now + 99));
  now += 100;
  assert(!accept_axis_write(angular_at_ms, 3, error));
  assert(!wheels_armed && goal_velocity_from_cmd[0] == 0 && goal_velocity[0] == 0);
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
void update_motor_status(uint32_t) {}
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
  bool deliver = true;
  uint32_t attempted_at = 0;
  bool tried_motion = false, moving = false;
  bool control_motors(float, float linear, float angular) {
    attempted_at = now;
    tried_motion = linear != 0 || angular != 0;
    if (deliver) moving = tried_motion;
    return deliver;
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
#endif

int main(int argc, char **argv) {
  assert(argc == 2 || argc == 3);
  const std::string test(argv[1]);
  const uint32_t phase = argc == 3 ? std::stoul(argv[2]) : 0;
  assert(phase < INTERVAL_MS_TO_CONTROL_MOTOR);
  const uint32_t start = test == "wrap" ? UINT32_MAX - 60 : 3;
  control_items.heart_beat = 1;
  step(start - 2);
  step(start - 1);
  control_items.heart_beat = 2;
  step(start, zero);
  assert(control_items.is_connect_ros2_node);
#ifdef CANDIDATE
  assert_locked();
  if (test == "boot") {
    step(20, reject_motion);
    assert_locked();
    assert(!motor_driver.tried_motion);
    return 0;
  }
  wheels_armed = true;  // Test fixture, never a board or protocol operation.
#endif
  step(start, motion);
  step(test == "wrap" ? start + 20 : 20 + phase);
  assert(motor_driver.moving && goal_velocity[0] != 0 && goal_velocity[1] != 0);

#ifdef CANDIDATE
  if (test == "active_bus_fault") {
    // Error on a fresh nonzero write, without heartbeat or axis expiration.
    motor_driver.deliver = false;
    step(40, motion);
    assert(motor_driver.attempted_at == 40 && motor_driver.tried_motion);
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
  if (test == "heartbeat_only" || test == "silence" || test == "linear_only" ||
      test == "angular_only" || test == "wrap" || test == "failed_delivery" ||
      test == "late_loop" || test == "deadline_write") {
    if (test == "heartbeat_only") ++control_items.heart_beat;
    if (test == "linear_only") step(53, [] { assert(write_axis(ADDR_CMD_VEL_LINEAR_X, 2)); });
    if (test == "angular_only") step(53, [] { assert(write_axis(ADDR_CMD_VEL_ANGULAR_Z, 3)); });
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
    assert(motor_driver.moving == (503 < next));
    if (next == 503) assert(motor_driver.attempted_at == next && !motor_driver.tried_motion);
    ++control_items.heart_beat;
    for (uint32_t t = 504; t <= next + 20; ++t) {
      step(t);
      if (t >= 505) assert(control_items.is_connect_ros2_node);
      assert_locked();
      assert(motor_driver.moving == (t < next));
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
  assert(motor_driver.attempted_at == 500 && motor_driver.moving);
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
