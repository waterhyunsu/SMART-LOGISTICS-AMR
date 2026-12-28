// Included only in the staged Waffle Pi driver. Never enable motor torque.
#pragma once
#include <array>
#include <atomic>
#include <chrono>
#include <cinttypes>
#include <csignal>
#include <cstring>
#include <mutex>
#include <thread>

#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include "turtlebot3_node/dynamixel_sdk_wrapper.hpp"
#include "turtlebot3_node/feedback_guard.hpp"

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
  using Imu = sensor_msgs::msg::Imu;
  using Odom = nav_msgs::msg::Odometry;
  using Device = robotis::turtlebot3::DynamixelSDKWrapper;
  Device & device_;
  std::mutex mutex_;
  Watchdog gate_;
  StopEvidence stop_;
  Telemetry telemetry_{sample().mono};
  std::atomic<bool> done_{false};
  std::atomic<int64_t> last_ok_{0};
  int64_t sensor_at_ = 0;
  uint32_t board_ms_ = 0;
  bool torque_ = false;
  bool feedback_failed_ = false;
  rclcpp::Subscription<Twist>::SharedPtr subscription_;
  rclcpp::Subscription<Imu>::SharedPtr imu_;
  rclcpp::Subscription<Odom>::SharedPtr odom_;
  std::thread worker_;

  // All fault writers hold mutex_ or run before the worker starts. Record
  // the first failing check, not a later symptom of the latched stop.
  const char * first_fault_ = nullptr;
  void fault(const char * reason) {
    if (!first_fault_) first_fault_ = reason;
    gate_.fault();
    device_.guard_fault = true;
  }
  template<class Vector>
  static bool finite(const Vector & v) {
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
  }
  static bool unit(const geometry_msgs::msg::Quaternion & q) {
    return std::abs(std::sqrt(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w) - 1.) <= .002;
  }
  template<size_t N>
  static bool covariance(const std::array<double, N> & values) {
    constexpr size_t width = N == 9 ? 3 : 6;
    for (size_t i = 0; i < N; ++i) {
      if (!std::isfinite(values[i]) || (i % (width+1) == 0 && values[i] < 0)) return false;
    }
    return true;
  }
  void observe(Telemetry::Source source, const std_msgs::msg::Header & h,
               const rclcpp::MessageInfo & info, bool valid) {
    const auto & gid = info.get_rmw_message_info().publisher_gid;
    const std::string owner(reinterpret_cast<const char *>(gid.data), sizeof(gid.data));
    std::lock_guard<std::mutex> lock(mutex_);
    if (!valid || h.stamp.sec <= 0 || h.stamp.nanosec >= 1000000000u ||
        !telemetry_.receive(sample(), source,
          static_cast<int64_t>(h.stamp.sec)*1000000000 + h.stamp.nanosec, owner)) {
      fault(source == Telemetry::odom ? "odom_input" : "corrected_imu_input");
    }
  }
  void write_once() {
    // Wait for the serial port BEFORE checking expiry. Never enqueue a frozen
    // velocity behind a stalled sensor read. Only this worker writes speed.
    bool zero = false;
    const bool ok = device_.write_guarded([this, &zero](uint8_t * bytes) {
      std::lock_guard<std::mutex> lock(mutex_);
      const auto t = sample();
      if (done_.load() || !rclcpp::ok()) fault("shutdown");
      else if (!torque_) fault("torque_off");
      else if (!sensor_at_ || t.mono-sensor_at_ >= 180000000) fault("board_lease");
      else if (device_.guard_fault.load()) fault("serial");
      else if (telemetry_.expired(t)) fault("telemetry_lease");
      const auto signal_time = request.exchange(0);
      if (!telemetry_.ready(t, t.mono)) gate_.reject();
      if (signal_time && stop_.ready(signal_time) &&
          telemetry_.ready(t, signal_time) && last_ok_.load() > 0 &&
          t.mono-last_ok_.load() < 100000000) {
        gate_.approve(t, signal_time);
      }
      const Command c = gate_.output(t);
      zero = !c.linear && !c.angular;
      if (!zero) stop_.motion();
      std::memcpy(bytes, &c.linear, 4);
      std::memcpy(bytes+20, &c.angular, 4);
    });
    std::lock_guard<std::mutex> lock(mutex_);
    if (!ok) {
      fault("write_ack");
      last_ok_ = 0;
    } else {
      const auto now = sample();
      if (zero && !gate_.moving()) stop_.zero_ack(now.mono);
      last_ok_ = telemetry_.ready(now, now.mono) ? now.mono : 0;
    }
  }

public:
  DriverGuard(rclcpp::Node & node, Device & device, int64_t initial_read_started)
  : device_(device) {
    // The pre-executor read is only a baseline. It neither counts toward a
    // stop nor gains extra lifetime while ROS publishers and services start.
    if (initial_read_started <= 0 || initial_read_started > sample().mono) fault("startup_time");
    feedback(initial_read_started, 0);
    if (!node.declare_parameter<bool>("enable_stamped_cmd_vel", true) ||
        node.get_parameter("use_sim_time").as_bool()) {
      throw std::runtime_error("Guard requires stamped commands and a system clock");
    }
    request = 0;
    if (std::signal(SIGUSR1, acknowledge) == SIG_ERR) {
      throw std::runtime_error("Guard could not register local acknowledgement");
    }
    // Observe delivered samples over DDS, including the local odometry output.
    // Intra-process callbacks do not reliably carry the publisher GID.
    rclcpp::SubscriptionOptions options;
    options.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;
    const auto qos = rclcpp::QoS(5).reliable().durability_volatile();
    imu_ = node.create_subscription<Imu>("/moveit/imu_corrected", qos,
      [this](Imu::ConstSharedPtr m, const rclcpp::MessageInfo & info) {
        observe(Telemetry::corrected, m->header, info,
                m->header.frame_id == "imu_link" && unit(m->orientation) &&
                finite(m->angular_velocity) && finite(m->linear_acceleration) &&
                covariance(m->orientation_covariance) && covariance(m->angular_velocity_covariance) &&
                covariance(m->linear_acceleration_covariance));
      }, options);
    odom_ = node.create_subscription<Odom>("odom", qos,
      [this](Odom::ConstSharedPtr m, const rclcpp::MessageInfo & info) {
        observe(Telemetry::odom, m->header, info,
                m->header.frame_id == "odom" && m->child_frame_id == "base_footprint" &&
                finite(m->pose.pose.position) && unit(m->pose.pose.orientation) &&
                finite(m->twist.twist.linear) && finite(m->twist.twist.angular) &&
                covariance(m->pose.covariance) && covariance(m->twist.covariance));
      }, options);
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
        if ((v.x != 0 || w.z != 0) && !gate_.moving() && !stop_.ready(t.mono)) {
          gate_.reject();
          return;
        }
        gate_.receive(t, static_cast<int64_t>(s.sec)*1000000000 + s.nanosec,
                      source, v.x, w.z);
        if (gate_.moving()) stop_.motion();
      });
    worker_ = std::thread([this] {
      while (!done_.load()) {
        write_once();
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
      }
      for (int n=0; n<3; ++n) write_once();
    });
  }

  // Graph queries run on the ROS executor, never on the serial worker or
  // under the guard mutex. A stalled executor cannot extend their lease.
  void check_sources(rclcpp::Node & node) {
    const auto topics = node.get_node_topics_interface();
    const std::array<std::string, Telemetry::count> names{
      topics->resolve_topic_name("imu"), topics->resolve_topic_name("joint_states"),
      imu_->get_topic_name(), odom_->get_topic_name()};
    const char * expected[] = {"turtlebot3_node", "turtlebot3_node",
                               "moveit_imu_corrector", "diff_drive_controller"};
    Telemetry::Sources sources;
    bool valid = true;
    for (size_t i = 0; i < names.size(); ++i) {
      const auto publishers = node.get_publishers_info_by_topic(names[i]);
      if (publishers.empty()) continue;
      const auto & first = publishers.front();
      // Fast DDS can discover a GID before ROS has associated a node name.
      // Keep startup locked. Once established, loss of identity is a fault.
      if (publishers.size() == 1 && first.node_name() == "_NODE_NAME_UNKNOWN_") continue;
      if (publishers.size() != 1 || first.node_name() != expected[i] ||
          first.node_namespace() != "/") {
        valid = false;
        break;
      }
      const auto & gid = first.endpoint_gid();
      sources[i].assign(reinterpret_cast<const char *>(gid.data()), gid.size());
    }
    const bool multiple_commands = node.count_publishers(subscription_->get_topic_name()) > 1;
    std::lock_guard<std::mutex> lock(mutex_);
    if (!valid || !telemetry_.graph(sample(), sources)) fault("source_graph");
    if (multiple_commands) gate_.reject();
  }

  // A failed SDK read leaves the previous data in memory. Do not re-stamp
  // that sample as fresh, even when the ROS timer itself is still running.
  bool feedback(int64_t read_started, int64_t stamp) {
    const auto board_ms = device_.get_data_from_device<uint32_t>(10, 4);
    const bool torque = device_.get_data_from_device<uint8_t>(149, 1) == 1;
    const bool stopped = device_.get_data_from_device<int32_t>(128, 4) == 0 &&
                         device_.get_data_from_device<int32_t>(132, 4) == 0;
    const std::array<int32_t, 2> ticks{device_.get_data_from_device<int32_t>(136, 4),
                                       device_.get_data_from_device<int32_t>(140, 4)};
    const bool usable = device_.get_data_from_device<int8_t>(18, 1) == 0 &&
                        device_.get_data_from_device<uint8_t>(26, 1) == 0 &&
                        device_.get_data_from_device<uint8_t>(27, 1) == 0 &&
                        device_.get_data_from_device<int32_t>(42, 4) >= 1120;
    std::unique_lock<std::mutex> lock(mutex_);
    const auto now = sample().mono;
    const auto timing = classify_feedback(board_ms_, board_ms, sensor_at_, now);
    if (!torque || !usable || timing.reason || device_.guard_fault) {
      fault(!torque ? "torque_off" : !usable ? "board_status" :
            timing.reason ? timing.reason : "serial");
    }
    if (gate_.failed()) {
      // Later reads compare against a frozen baseline. Only the first
      // rejection is diagnostic. Never log while holding the worker lock.
      const bool first = !feedback_failed_;
      feedback_failed_ = true;
      const char * origin = first_fault_ ? first_fault_ : "gate";
      lock.unlock();
      if (first) {
        RCLCPP_ERROR(rclcpp::get_logger("moveit_guard"),
          "Guard first_check=%s OpenCR reason=%s board_delta_ms=%" PRId64 " host_delta_ns=%" PRId64,
          origin, timing.reason ? timing.reason : "timing_ok",
          timing.board_delta_ms, timing.host_delta_ns);
      }
      return false;
    }
    board_ms_ = board_ms;
    torque_ = torque;
    sensor_at_ = stamp ? now : read_started;
    if (stamp) telemetry_.produced(stamp);
    if (!gate_.moving() && !stop_.wheels(read_started, now, stopped, ticks)) gate_.reject();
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
