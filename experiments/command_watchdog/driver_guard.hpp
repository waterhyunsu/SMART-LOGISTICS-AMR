// Included only in the staged Waffle Pi driver. Never enable motor torque.
#pragma once
#include <array>
#include <atomic>
#include <chrono>
#include <csignal>
#include <cstring>
#include <mutex>
#include <thread>

#include <geometry_msgs/msg/twist_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include "turtlebot3_node/dynamixel_sdk_wrapper.hpp"
#include "turtlebot3_node/watchdog.hpp"

namespace moveit_guard {
inline Time sample() {
  using namespace std::chrono;
  return {duration_cast<nanoseconds>(steady_clock::now().time_since_epoch()).count(),
          duration_cast<nanoseconds>(system_clock::now().time_since_epoch()).count()};
}

// Process-local operator acknowledgement, never a ROS arm topic.
// A stale signal cannot be consumed on another connection.
inline std::atomic<int64_t> request{0};
static_assert(std::atomic<int64_t>::is_always_lock_free);
inline void acknowledge(int) {
  timespec now{};
  if (clock_gettime(CLOCK_MONOTONIC, &now) == 0) {
    request.store(now.tv_sec * 1000000000LL + now.tv_nsec);
  }
}

class DriverGuard {
  using Twist = geometry_msgs::msg::TwistStamped;
  using Device = robotis::turtlebot3::DynamixelSDKWrapper;
  Device & device_;
  std::mutex mutex_;
  Watchdog gate_;
  std::atomic<bool> done_{false};
  std::atomic<int64_t> last_ok_{0};
  int64_t sensor_at_ = 0;
  uint32_t board_ms_ = 0;
  int stationary_ = 0;
  bool torque_ = false;
  rclcpp::Subscription<Twist>::SharedPtr subscription_;
  std::thread worker_;

  void write_once() {
    // Wait for the serial port BEFORE checking expiry. Never enqueue a frozen
    // velocity behind a stalled sensor read. Only this worker writes speed.
    const bool ok = device_.write_guarded([this](uint8_t * bytes) {
      std::lock_guard<std::mutex> lock(mutex_);
      const auto t = sample();
      if (done_.load() || !rclcpp::ok() || !torque_ || !sensor_at_ ||
          t.mono-sensor_at_ >= 180000000 || device_.guard_fault.load()) {
        gate_.fault();
        device_.guard_fault = true;
      }
      const auto signal_time = request.exchange(0);
      if (signal_time && stationary_ >= 4 && last_ok_.load() > 0 &&
          t.mono-last_ok_.load() < 100000000) {
        gate_.approve(t, signal_time);
      }
      const Command c = gate_.output(t);
      std::memcpy(bytes, &c.linear, 4);
      std::memcpy(bytes+20, &c.angular, 4);
    });
    if (!ok) {
      device_.guard_fault = true;
      last_ok_ = 0;
      std::lock_guard<std::mutex> lock(mutex_);
      gate_.fault();
    } else {
      last_ok_ = sample().mono;
    }
  }

public:
  DriverGuard(rclcpp::Node & node, Device & device)
  : device_(device) {
    feedback();
    if (!node.declare_parameter<bool>("enable_stamped_cmd_vel", true) ||
        node.get_parameter("use_sim_time").as_bool()) {
      throw std::runtime_error("Guard requires stamped commands and a system clock");
    }
    request = 0;
    if (std::signal(SIGUSR1, acknowledge) == SIG_ERR) {
      throw std::runtime_error("Guard could not register local acknowledgement");
    }
    subscription_ = node.create_subscription<Twist>(
      "cmd_vel", rclcpp::QoS(1).reliable().durability_volatile(),
      [this](Twist::ConstSharedPtr m, const rclcpp::MessageInfo & info) {
        const auto & gid = info.get_rmw_message_info().publisher_gid;
        const auto & s = m->header.stamp;
        const auto & v = m->twist.linear;
        const auto & w = m->twist.angular;
        const std::string source(reinterpret_cast<const char *>(gid.data), sizeof(gid.data));
        const bool single = subscription_->get_publisher_count() == 1;
        std::lock_guard<std::mutex> lock(mutex_);
        const auto t = sample();
        if (!single || source.find_first_not_of(char(0)) == std::string::npos ||
            s.sec <= 0 || s.nanosec >= 1000000000u ||
            v.y != 0 || v.z != 0 || w.x != 0 || w.y != 0) {
          gate_.reject();
          return;
        }
        if ((v.x != 0 || w.z != 0) && !gate_.moving() && stationary_ < 4) {
          gate_.reject();
          return;
        }
        gate_.receive(t, static_cast<int64_t>(s.sec)*1000000000 + s.nanosec,
                      source, v.x, w.z);
      });
    worker_ = std::thread([this] {
      while (!done_.load()) {
        write_once();
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
      }
      for (int n=0; n<3; ++n) write_once();
    });
  }

  // A failed SDK read leaves the previous data in memory. Do not re-stamp
  // that sample as fresh, even when the ROS timer itself is still running.
  bool feedback() {
    const auto board_ms = device_.get_data_from_device<uint32_t>(10, 4);
    const bool torque = device_.get_data_from_device<uint8_t>(149, 1) == 1;
    const bool stopped = device_.get_data_from_device<int32_t>(128, 4) == 0 &&
                         device_.get_data_from_device<int32_t>(132, 4) == 0;
    const bool usable = device_.get_data_from_device<int8_t>(18, 1) == 0 &&
                        device_.get_data_from_device<uint8_t>(26, 1) == 0 &&
                        device_.get_data_from_device<uint8_t>(27, 1) == 0 &&
                        device_.get_data_from_device<int32_t>(42, 4) >= 1120;
    std::lock_guard<std::mutex> lock(mutex_);
    const auto now = sample().mono;
    const bool fresh = !sensor_at_ ||
      (board_ms > board_ms_ && board_ms - board_ms_ < 180 && now-sensor_at_ < 180000000);
    if (!torque || !usable || !fresh) {
      gate_.fault();
      device_.guard_fault = true;
    }
    if (!fresh) return false;
    board_ms_ = board_ms;
    torque_ = torque;
    sensor_at_ = now;
    stationary_ = stopped ? std::min(4, stationary_+1) : 0;
    return true;
  }
  bool healthy() const {
    const auto ok = last_ok_.load();
    return !device_.guard_fault && ok > 0 && sample().mono-ok < 100000000;
  }
  ~DriverGuard() {
    done_ = true;
    worker_.join();
    std::signal(SIGUSR1, SIG_IGN);
  }
};
}  // namespace moveit_guard
