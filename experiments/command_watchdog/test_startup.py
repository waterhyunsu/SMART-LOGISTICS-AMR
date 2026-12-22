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
namespace rclcpp { struct Time { int64_t nanoseconds() {return ms*1000000;} }; }
#define RCLCPP_ERROR(...) ((void)0)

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
  void check_sources(struct TurtleBot3 &) {}
  bool feedback(int64_t started, int64_t stamp) {
    assert(started == stamp);
    if (moveit_guard::classify_feedback(previous, board, last, stamp).reason) return false;
    previous = board;
    last = stamp;
    return true;
  }
};
struct TurtleBot3 {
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

  for (auto [host, board] : {std::pair{1098, 1000}, {1180, 1179}, {1179, 1180}}) {
    TurtleBot3 invalid;
    invalid.guard.board = board;
    invalid.timer.dispatch(host);
    assert(invalid.sdk.reads == 1 && invalid.sensor.count == 0 && invalid.timer.resets == 0);
  }
}
'''
