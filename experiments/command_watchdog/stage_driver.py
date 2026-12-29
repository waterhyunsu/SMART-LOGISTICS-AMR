"""Build inputs for a separate, version-checked Jazzy Waffle Pi experiment."""
import argparse
import hashlib
from pathlib import Path
import shutil

HERE = Path(__file__).resolve().parent
BASE = {
    'src/turtlebot3.cpp': 'b9320febf38e78f480b9a94a702f19ba24554703d190a406686437b220e935a4',
    'include/turtlebot3_node/turtlebot3.hpp': '8de3d0f0ff11a6e36e713a607846b51b14c9098f7c6a90ffabdf98397892adda',
    'src/dynamixel_sdk_wrapper.cpp': '0082a155ffb6b60f1f8f2f703fc67f2d8ad5f37e0d4e52f66777915577476e1c',
    'src/node_main.cpp': '5104933c393f32e2944e9f361ae8e52e72ed93c970a41e8ba8063cb1776598f2',
    'src/odometry.cpp': '92648471d089b24f2612141e9bf1c4fd3384bdb713dd43cc815eb3e526814318',
    'include/turtlebot3_node/odometry.hpp': '7a0aaa01f0d6ec7deeff44ea4d34d93228e74e5d93e6ee0fc821b7b25eb01791',
    'include/turtlebot3_node/control_table.hpp': '582f3fa1888e206a20c28dd5cc255645b566ebe8548057317c598e0eb61e5aee',
    'include/turtlebot3_node/dynamixel_sdk_wrapper.hpp': 'ddf4f7a3185712ec80b3ff066a504a1c918602d8581d115ef13bd66ff8528783',
    'src/devices/motor_power.cpp': 'db5cbc2070cd94727ed41d9bfd7dc11656440378c793732693b4f690c858acc2',
    'CMakeLists.txt': '8ae4bbefa884afb98263a0069383e22604cfd5ab94dea6175c0c96dd4e7d5795',
}


def replace(path, old, new):
    text = path.read_text()
    if text.count(old) != 1:
        raise ValueError(f"Unexpected driver layout in {path}")
    path.write_text(text.replace(old, new))


def stage(src, dest, hardware=False):
    if dest.resolve().is_relative_to(src.resolve()):
        raise ValueError('Use a new workspace outside the source package')
    for name, expected in BASE.items():
        if hashlib.sha256((src/name).read_bytes()).hexdigest() != expected:
            raise ValueError(f'Unreviewed driver version: {name}')
    dest.mkdir(parents=True, exist_ok=False)
    for name in ('src', 'include', 'param'):
        shutil.copytree(src/name, dest/name)
    for name in ('package.xml', 'CMakeLists.txt'):
        shutil.copyfile(src/name, dest/name)
    inc = dest/'include/turtlebot3_node'
    for name in ('watchdog.hpp', 'feedback_guard.hpp', 'driver_guard.hpp'):
        shutil.copyfile(HERE/name, inc/name)
    main = dest/'src/node_main.cpp'
    # Never fall back to a real device if a test argument is missed.
    replace(main, 'std::string usb_port = "/dev/ttyACM0";', 'std::string usb_port;')
    port = ('usb_port != "/dev/ttyACM0"' if hardware else
            'usb_port.rfind("/dev/pts/", 0) != 0 || usb_port.size() <= 9 || '
            'usb_port.find_first_not_of("0123456789", 9) != std::string::npos')
    replace(main, '  rclcpp::executors::SingleThreadedExecutor executor;',
            '  if (' + port + ') return 42;\n  rclcpp::executors::SingleThreadedExecutor executor;')
    # Wheel and corrected IMU stamps originate from the same OpenCR read.
    # Do not let a neighbouring sample (or a raw-IMU remap) satisfy this check.
    odom = inc/'odometry.hpp'
    replace(odom, 'approximate_time.h', 'exact_time.h')
    replace(odom, 'sync_policies::ApproximateTime<', 'sync_policies::ExactTime<')
    odom = dest/'src/odometry.cpp'
    replace(odom, '  if (use_imu_) {\n    uint32_t queue_size = 10;', '''
  const auto topics = nh_->get_node_topics_interface();
  if (!use_imu_ || topics->resolve_topic_name("imu") !=
      topics->resolve_topic_name("/moveit/imu_corrected")) {
    throw std::runtime_error("Trial odometry requires the corrected IMU");
  }
  if (use_imu_) {
    uint32_t queue_size = 10;''')
    text = odom.read_text()
    start = text.index('    joint_state_imu_sync_->setInterMessageLowerBound(')
    end = text.index('    joint_state_imu_sync_->registerCallback(', start)
    odom.write_text(text[:start] + text[end:])
    # The worker and the ROS driver share the same protected SDK connection.
    sdk = inc/'dynamixel_sdk_wrapper.hpp'
    replace(sdk, '#include <mutex>', '#include <mutex>\n#include <atomic>')
    replace(sdk, '  bool is_connected_to_device();', '''  bool is_connected_to_device();
  std::atomic<bool> guard_fault{false};
  template<typename Select>
  bool write_guarded(Select select) {
    uint8_t data[24] = {};
    std::lock_guard<std::mutex> lock(sdk_mutex_);
    select(data);
    const bool ok = transmit(device_.id, 150, sizeof(data), data, nullptr);
    if (!ok) guard_fault = true;
    return ok;
  }
  template<typename Healthy>
  void heartbeat_if(Healthy healthy, uint8_t count) {
    std::lock_guard<std::mutex> lock(sdk_mutex_);
    if (!guard_fault && healthy() && !transmit(device_.id, 19, 1, &count, nullptr)) {
      guard_fault = true;
    }
  }
#ifdef MOVEIT_MOTOR_TIMER
  template<typename Healthy>
  bool echo_if(Healthy healthy, uint32_t event) {
    std::lock_guard<std::mutex> lock(sdk_mutex_);
    if (guard_fault || !event || !healthy()) return false;
    uint8_t data[4];
    for (unsigned i = 0; i < sizeof(data); ++i)
      data[i] = static_cast<uint8_t>(event >> (8 * i));
    const bool ok = transmit(device_.id, 144, sizeof(data), data, nullptr);
    if (!ok) guard_fault = true;
    return ok;
  }
#endif''')
    replace(sdk, '  bool write_register(', '''  bool transmit(uint8_t, uint16_t, uint16_t, uint8_t *, const char **);
  bool write_register(''')
    cpp = dest/'src/dynamixel_sdk_wrapper.cpp'
    # There is exactly one OpenCR per trial process. Once a transaction is lost,
    # a late reply must never be consumed as the reply to a later operation.
    replace(cpp, 'using robotis::turtlebot3::DynamixelSDKWrapper;', '''
using robotis::turtlebot3::DynamixelSDKWrapper;
namespace {
std::atomic<bool> serial_failed{false};  // Latched for the entire process.
}
''')
    replace(cpp, '  int32_t dxl_comm_result = COMM_RX_FAIL;', '''  if (serial_failed) {
    if (log) *log = "Serial fault latched";
    return false;
  }
  int32_t dxl_comm_result = COMM_RX_FAIL;''')
    replace(cpp, '  int32_t dxl_comm_result = COMM_TX_FAIL;', '''  const bool ok = transmit(id, address, length, data, log);
  if (!ok) guard_fault = true;
  return ok;
}

bool DynamixelSDKWrapper::transmit(
  uint8_t id, uint16_t address, uint16_t length, uint8_t * data, const char ** log)
{
  if (serial_failed) {
    // Best effort only. Never read an ACK or report success on this link again.
    if (((address == 150 && length == 24) || (address == 149 && length == 1)) &&
        std::all_of(data, data + length, [](uint8_t b) {return b == 0;})) {
      packetHandler_->writeTxOnly(portHandler_, id, address, length, data);
    }
    if (log) *log = "Serial fault latched";
    return false;
  }
  int32_t dxl_comm_result = COMM_TX_FAIL;''')
    replace(cpp, '    LOG_ERROR("DynamixelSDKWrapper", "Failed to read[%s]", log);',
            '    guard_fault = true;\n    LOG_ERROR("DynamixelSDKWrapper", "Failed to read[%s]", log);')
    text = cpp.read_text()
    start = text.index('bool DynamixelSDKWrapper::read_register(')
    failures = '    return false;'
    if text[start:].count(failures) != 6:
        raise ValueError('Unexpected SDK failure paths')
    cpp.write_text(text[:start] + text[start:].replace(
        failures, '    guard_fault = true;\n    serial_failed = true;\n    return false;'))
    replace(cpp, '    *msg = "Failed to write data" + std::string(log);',
            '    guard_fault = true;\n    *msg = "Failed to write data" + std::string(log);')
    # No torque-on request is permitted in the trial. Off also revokes the approval.
    replace(dest/'src/devices/motor_power.cpp', '  res->success = dxl_sdk_wrapper_->set_data_to_device(',
            '''  dxl_sdk_wrapper_->guard_fault = true;
  if (req.data) {
    res->success = false;
    res->message = "Trial driver does not enable torque";
    return;
  }
  res->success = dxl_sdk_wrapper_->set_data_to_device(''')
    node = inc/'turtlebot3.hpp'
    replace(node, '#include "turtlebot3_node/twist_subscriber.hpp"',
            '#include "turtlebot3_node/driver_guard.hpp"')
    replace(node, '  std::unique_ptr<TwistSubscriber> cmd_vel_sub_;',
            '''  int64_t initial_read_started_ = 0;
  bool first_periodic_read_ = true;
  std::unique_ptr<moveit_guard::DriverGuard> guard_;''')
    cpp = dest/'src/turtlebot3.cpp'
    # Construct the odometry controller before opening OpenCR. Its DDS
    # discovery can outlast the 180 ms deadline. Never reset a live guard.
    replace(node, '  explicit TurtleBot3(const std::string & usb_port);',
            '  TurtleBot3();\n  void start_board(const std::string & usb_port);')
    replace(cpp, 'TurtleBot3::TurtleBot3(const std::string & usb_port)', 'TurtleBot3::TurtleBot3()')
    replace(cpp, '''  init_dynamixel_sdk_wrapper(usb_port);
  check_device_status();

  add_motors();
  add_wheels();
  add_sensors();
  add_devices();''', '''  add_wheels();
}

void TurtleBot3::start_board(const std::string & usb_port)
{
  if (dxl_sdk_wrapper_) throw std::logic_error("OpenCR already initialized");
  if (!rclcpp::ok()) throw std::runtime_error("Shutdown before board startup");
  init_dynamixel_sdk_wrapper(usb_port);
  check_device_status();
  add_motors();
  add_devices();
  add_sensors();''')
    replace(main, 'std::make_shared<robotis::turtlebot3::TurtleBot3>(usb_port)',
            'std::make_shared<robotis::turtlebot3::TurtleBot3>()')
    replace(main, '  executor.spin();', '  turtlebot3->start_board(usb_port);\n  executor.spin();')
    # cmd_vel_callback is the last function in this exact, checked source.
    cpp.write_text(cpp.read_text().split('void TurtleBot3::cmd_vel_callback()')[0] +
                   '''void TurtleBot3::cmd_vel_callback()
{
  guard_ = std::make_unique<moveit_guard::DriverGuard>(
    *this, *dxl_sdk_wrapper_, initial_read_started_);
}
''')
    # add_sensors() reads the board before constructing JointState and the
    # services. The guard must age this baseline from the original transaction.
    replace(cpp, '''  dxl_sdk_wrapper_->read_data_set();
  sensors_.push_back(''', '''  initial_read_started_ = moveit_guard::sample().mono;
  dxl_sdk_wrapper_->read_data_set();
  if (dxl_sdk_wrapper_->guard_fault) {
    throw std::runtime_error("Initial joint state read failed");
  }
  sensors_.push_back(''')
    # Discovery may still delay the executor. Keep the first
    # overdue read, then base the next deadline on that successful read once.
    replace(cpp, '      rclcpp::Time now = this->now();', '''      static thread_local int64_t previous_end = 0;
      const auto begin = moveit_guard::sample().mono;
      const auto idle = begin - (previous_end ? previous_end : initial_read_started_);
      try {
        guard_->check_sources(*this);
      } catch (const rclcpp::exceptions::RCLError &) {
        // SIGINT can invalidate the graph during a publisher query.
        if (rclcpp::ok()) throw;
        return;
      }
      const auto read_started = moveit_guard::sample().mono;
      rclcpp::Time now = this->now();''')
    replace(cpp, '      for (const auto & sensor : sensors_) {',
            '''      const auto read_end = moveit_guard::sample().mono;
      const bool accepted = guard_->feedback(read_started, now.nanoseconds());
      if (idle >= 90000000 || read_end - begin >= 25000000 || !accepted) {
        RCLCPP_WARN(this->get_logger(),
          "OpenCR us idle=%ld graph=%ld read=%ld accepted=%d",
          long(idle/1000), long((read_started-begin)/1000), long((read_end-read_started)/1000),
          int(accepted));
      }
      previous_end = moveit_guard::sample().mono;
      if (!accepted) {
        RCLCPP_ERROR(this->get_logger(), "Guard locked; feedback rejected");
        return;
      }
      if (first_periodic_read_) {
        publish_timer_->reset();
        first_periodic_read_ = false;
      }
      for (const auto & sensor : sensors_) {''')
    replace(cpp, '''      for (const auto & sensor : sensors_) {
        sensor->publish(now, dxl_sdk_wrapper_);
      }''', '''      size_t index = 0;
      for (const auto & sensor : sensors_) {
        const auto before = moveit_guard::sample().mono;
        sensor->publish(now, dxl_sdk_wrapper_);
        const auto elapsed = moveit_guard::sample().mono - before;
        if (elapsed >= 15000000) {
          RCLCPP_WARN(this->get_logger(), "OpenCR sensor=%zu publish_us=%ld",
            index, long(elapsed/1000));
        }
        ++index;
      }
      previous_end = moveit_guard::sample().mono;''')
    # OpenCR calibrates at power-up. Its extra calibration write can block
    # longer than a serial transaction. Never exempt it from the watchdog.
    text = cpp.read_text()
    start = text.index('    std::string sdk_msg;', text.index('void TurtleBot3::check_device_status()'))
    end = text.index('  } else {', start)
    cpp.write_text(text[:start] + '''    if (!dxl_sdk_wrapper_->write_guarded([](uint8_t *) {})) {
      throw std::runtime_error("Initial zero not acknowledged");
    }
    dxl_sdk_wrapper_->read_data_set();
    if (dxl_sdk_wrapper_->guard_fault ||
        dxl_sdk_wrapper_->get_data_from_device<uint8_t>(59, 1) != 0) {
      throw std::runtime_error("Initial read failed or IMU calibration in progress");
    }
    RCLCPP_INFO(this->get_logger(), "Using existing OpenCR gyro calibration");
''' + text[end:])
    replace(cpp, '  parameter_event_callback();', '  // No dynamic motor tuning in the trial.')
    replace(cpp, '''  devices_["reset"] =
    new devices::Reset(node_handle_, dxl_sdk_wrapper_, "reset");''',
            '  // No IMU reset while the trial driver is active.')
    text = cpp.read_text()
    start = text.index('      std::string msg;', text.index('void TurtleBot3::heartbeat_timer('))
    end = text.index('      count++;', start)
    cpp.write_text(text[:start] + '''      dxl_sdk_wrapper_->heartbeat_if(
        [this] {return guard_->healthy();}, count);
''' + text[end:])


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source', type=Path)
    parser.add_argument('destination', type=Path)
    parser.add_argument('--hardware-build', action='store_true',
                        help='Prepare a separate hardware build for team review only')
    args = parser.parse_args()
    stage(args.source, args.destination, args.hardware_build)
