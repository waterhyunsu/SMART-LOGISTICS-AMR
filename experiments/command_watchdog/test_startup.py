"""Run the staged timer callback against a deterministic clock, without ROS or a port."""
import os
from pathlib import Path
import subprocess

import pytest

from stage_driver import stage


def test_late_first_callback(tmp_path):
    source = os.getenv('TB3_NODE_SRC')
    if not source:
        pytest.skip('Set TB3_NODE_SRC to the reviewed Jazzy turtlebot3_node source')
    staged = tmp_path / 'driver'
    stage(Path(source), staged)
    cpp = (staged / 'src/turtlebot3.cpp').read_text()
    start = cpp.index('void TurtleBot3::publish_timer(')
    end = cpp.index('void TurtleBot3::heartbeat_timer(', start)
    test = tmp_path / 'startup'
    subprocess.run(['g++', '-std=c++17', '-Wall', '-Wextra', '-Werror', '-x', 'c++',
                    '-I', staged / 'include/turtlebot3_node', '-', '-o', test],
                   input=FIXTURE + cpp[start:end] + CASES, text=True, check=True)
    subprocess.run([test], check=True)


FIXTURE = r'''
#include "feedback_guard.hpp"
#include <cassert>
#include <chrono>
#include <functional>
using namespace std::chrono_literals;
int64_t ms = 1000;
namespace moveit_guard { Time sample() { return {ms*1000000, ms*1000000}; } }
namespace rclcpp {
namespace exceptions { struct RCLError {}; }
bool running = true;
bool ok() {return running;}
struct Time { int64_t nanoseconds() {return ms*1000000;} }; }
#define RCLCPP_ERROR(...) ((void)0)
#define RCLCPP_WARN(...) ((void)0)

struct Timer {
  std::function<void()> callback;
  int64_t due = 1050;
  int resets = 0;
  void reset() {++resets; due = ms + 50;}
  void dispatch(int64_t when) {
    assert(when >= due);
    ms = when;
    do { due += 50; } while (due <= ms);
    callback();
  }
};
struct Device { int reads = 0; void read_data_set() {++reads;} };
struct Sensor { int count = 0; void publish(rclcpp::Time, Device *) {++count;} };
struct Guard {
  int64_t last = 1000000000;
  uint32_t board = 1000, previous = 1000;
  bool fail_graph = false;
  void check_sources(struct TurtleBot3 &) {
    if (fail_graph) throw rclcpp::exceptions::RCLError{};
  }
  bool feedback(int64_t started, int64_t stamp) {
    assert(started == stamp);
    if (moveit_guard::classify_feedback(previous, board, last, stamp).reason) return false;
    previous = board;
    last = stamp;
    return true;
  }
};
struct TurtleBot3 {
  int64_t initial_read_started_ = 1000000000;
  bool first_periodic_read_ = true;
  Timer timer, *publish_timer_;
  Device sdk, *dxl_sdk_wrapper_ = &sdk;
  Guard guard, *guard_ = &guard;
  Sensor sensor, *sensors_[1] = {&sensor};
  rclcpp::Time now() {return {};}
  Timer *create_wall_timer(std::chrono::milliseconds period, std::function<void()> callback) {
    assert(period == 50ms);
    timer.callback = callback;
    return &timer;
  }
  void publish_timer(std::chrono::milliseconds);
  TurtleBot3() {publish_timer(50ms);}
};
'''

CASES = r'''
int main() {
  TurtleBot3 node;
  node.guard.board = 1098;
  node.timer.dispatch(1098);  // 48 ms late, previously just 2 ms before the next read.
  assert(node.sdk.reads == 1 && node.sensor.count == 1 && node.timer.due == 1148);
  node.guard.board = 1150;
  node.timer.dispatch(1150);
  assert(node.timer.due == 1198 && node.timer.resets == 1 && node.sensor.count == 2);
  node.timer.dispatch(1198);  // Duplicate board time after startup still fails.
  assert(node.sensor.count == 2 && node.timer.resets == 1);

  TurtleBot3 closing;
  closing.guard.fail_graph = true;
  try {closing.timer.dispatch(1050); assert(false);}
  catch (const rclcpp::exceptions::RCLError &) {}
  rclcpp::running = false;
  closing.timer.dispatch(1100);
  assert(!closing.sdk.reads && !closing.sensor.count);
  rclcpp::running = true;
  for (auto [host, board] : {std::pair{1098, 1000}, {1180, 1179}, {1179, 1180}}) {
    TurtleBot3 invalid;
    invalid.guard.board = board;
    invalid.timer.dispatch(host);
    assert(invalid.sdk.reads == 1 && invalid.sensor.count == 0 && invalid.timer.resets == 0);
  }
}
'''


@pytest.mark.parametrize("hardware", [False, True])
def test_controller_discovery_precedes_board_open(tmp_path, hardware):
    """Exercise generated startup order with delayed discovery, no SDK or ROS."""
    source = os.getenv('TB3_NODE_SRC')
    if not source:
        pytest.skip('Set TB3_NODE_SRC to the reviewed Jazzy turtlebot3_node source')
    staged = tmp_path / 'driver'
    stage(Path(source), staged, hardware=hardware)
    cpp = (staged / 'src/turtlebot3.cpp').read_text()
    ctor = cpp[cpp.index('TurtleBot3::TurtleBot3()'):cpp.index('void TurtleBot3::start_board(')]
    assert 'add_wheels();' in ctor and 'dxl_sdk_wrapper' not in ctor
    board = cpp[cpp.index('void TurtleBot3::start_board('):cpp.index('TurtleBot3::Wheels *')]
    main = (staged / 'src/node_main.cpp').read_text()
    sequence = main[main.index('  auto turtlebot3 ='):main.index('  rclcpp::shutdown();')]
    test = tmp_path / 'ordering'
    subprocess.run(['g++', '-std=c++17', '-Wall', '-Wextra', '-Werror', '-x', 'c++',
                    '-', '-o', test], text=True, check=True, input=ORDER + board + '''
int main() {
  std::string usb_port = "mock";
  Executor executor;
''' + sequence + '''
  assert(opened == 290 && ready && spins == 1);
  try { turtlebot3->start_board(usb_port); assert(false); }
  catch (const std::logic_error &) {}
}
''')
    subprocess.run([test], check=True)


ORDER = r'''
#include <memory>
#include <cassert>
#include <stdexcept>
#include <string>
int elapsed = 0, opened = -1, spins = 0, registered = 0;
bool ready = false;
namespace rclcpp {bool ok() {return true;}}
namespace robotis::turtlebot3 {
struct TurtleBot3 {
  float separation = 1, radius = 1;
  bool dxl_sdk_wrapper_ = false;
  TurtleBot3 *get_wheels() { return this; }
  void start_board(const std::string &);
  void init_dynamixel_sdk_wrapper(const std::string &) {
    assert(registered == 2 && opened == -1);
    opened = elapsed;
    dxl_sdk_wrapper_ = true;
  }
  void check_device_status() {}
  void add_motors() {}
  void add_devices() {}
  void add_sensors() {}
  void run() { ready = true; }
};
struct DiffDriveController {
  DiffDriveController(float, float) { elapsed += 290; }
};
}
using robotis::turtlebot3::TurtleBot3;
struct Executor {
  template<class T> void add_node(T) { ++registered; }
  void spin() { assert(ready && elapsed == opened); ++spins; }
};
'''
