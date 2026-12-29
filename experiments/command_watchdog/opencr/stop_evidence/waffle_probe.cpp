// Host-only probe. No device, transport, ROS runtime or firmware image.
#include <cassert>
#include <cstdint>
#include <cstring>
#include <string_view>

static uint32_t now;
uint32_t millis() { return now; }
struct {
  uint8_t heart_beat{};
  bool debug_mode{}, is_connect_ros2_node{};
} control_items;

enum VelocityType { LINEAR, ANGULAR };
float goal_velocity[2]{}, goal_velocity_from_cmd[2]{};
float goal_velocity_from_button[2]{}, goal_velocity_from_rc100[2]{};
struct { void setLedPattern(float, float) {} } sensors;
struct Model { float wheel_separation = .287f; } model;
const auto *p_tb3_model_info = &model;
bool get_connection_state_with_motors() { return true; }
struct {
  bool delivered = true;
  uint32_t attempted_at{}, calls{}, deliveries{};
  float requested_v{}, requested_w{};
  float linear{}, angular{};
  bool control_motors(float, float v, float w) {
    ++calls;
    attempted_at = now;
    requested_v = v;
    requested_w = w;
    if (delivered) { ++deliveries; linear = v; angular = w; }
    return delivered;
  }
} motor_driver;

#include "upstream.inc"

void step(uint32_t t) {
  now = t;
  update_connection_state_with_ros2_node();
  motor_tick();
}

bool fresh_zero(uint32_t calls, uint32_t deliveries) {
  return motor_driver.calls == calls + 1 && motor_driver.attempted_at == 540 &&
         motor_driver.deliveries == deliveries + 1 &&
         goal_velocity_from_cmd[0] == 0 && goal_velocity_from_cmd[1] == 0 &&
         goal_velocity[0] == 0 && goal_velocity[1] == 0 &&
         motor_driver.requested_v == 0 && motor_driver.requested_w == 0 &&
         motor_driver.linear == 0 && motor_driver.angular == 0;
}

int main(int argc, char **argv) {
  assert(argc == 2);
  const std::string_view test = argv[1];
  control_items.heart_beat = 1;
  step(1);
  // The first loop after a connection transition resets the reference time.
  if (test == "initial_transition") {
    step(41);
    step(501);
    assert(control_items.is_connect_ros2_node);
    step(541);
    assert(!control_items.is_connect_ros2_node);
    return 0;
  }
  step(2);
  control_items.heart_beat = 2;
  step(3);
  goal_velocity_from_cmd[0] = .02f;
  goal_velocity_from_cmd[1] = .03f;
  for (uint32_t t = 4; t <= 502; ++t) {
    if (test == "repeat") control_items.heart_beat = 2;
    if (test == "heartbeat_only" && t % 100 == 0) ++control_items.heart_beat;
    if (test == "debug") control_items.debug_mode = true;
    step(t);
  }
  assert(control_items.is_connect_ros2_node && motor_driver.attempted_at == 500);
  assert(motor_driver.linear == .02f && motor_driver.angular == .03f);
  if (test == "blocked_loop") {
    step(900);
    assert(motor_driver.attempted_at == 900 && motor_driver.linear == 0);
    return 0;
  }
  if (test == "heartbeat_only" || test == "debug") {
    step(520);
    assert(control_items.is_connect_ros2_node && motor_driver.linear == .02f);
    return 0;
  }
  step(503);
  assert(!control_items.is_connect_ros2_node && motor_driver.linear == .02f);
  step(504);
  if (test == "early_reconnect") ++control_items.heart_beat;
  if (test == "bus_loss") motor_driver.delivered = false;
  if (test == "button") goal_velocity_from_button[0] = .05f;
  const auto before = motor_driver.deliveries;
  for (uint32_t t = 505; t <= 520; ++t) step(t);
  assert(motor_driver.attempted_at == 520);
  if (test == "early_reconnect") {
    assert(control_items.is_connect_ros2_node && motor_driver.deliveries == before + 1);
    assert(goal_velocity_from_cmd[0] == .02f && goal_velocity_from_cmd[1] == .03f);
    assert(motor_driver.linear == .02f && motor_driver.angular == .03f);
    return 0;
  }
  assert(goal_velocity_from_cmd[0] == 0 && goal_velocity_from_cmd[1] == 0);
  if (test == "bus_loss") {
    assert(goal_velocity[0] == 0 && goal_velocity[1] == 0);
    assert(motor_driver.requested_v == 0 && motor_driver.requested_w == 0);
    assert(motor_driver.deliveries == before);
    assert(motor_driver.linear == .02f && motor_driver.angular == .03f);
  } else if (test == "button") {
    assert(motor_driver.linear == .05f);
  } else {
    const bool skip = test == "skip_540";
    assert(test == "silence" || test == "repeat" || test == "late_reconnect" || skip);
    assert(motor_driver.linear == 0 && motor_driver.angular == 0);
    if (test == "late_reconnect" || skip) {
      ++control_items.heart_beat;
      step(521);
      const auto calls = motor_driver.calls;
      const auto deliveries = motor_driver.deliveries;
      if (skip) {
        now = 540;
        update_connection_state_with_ros2_node();
        assert(motor_driver.attempted_at == 520 && motor_driver.calls == calls);
        assert(!fresh_zero(calls, deliveries));
      } else {
        step(540);
        if (!fresh_zero(calls, deliveries)) return 54;
      }
      assert(control_items.is_connect_ros2_node);
    }
  }
}
