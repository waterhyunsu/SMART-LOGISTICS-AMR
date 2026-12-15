// Real Jazzy BackUp BT client against a delayed action server. No velocity is published.
#include "backup_permit.hpp"
#include "checked_motion.hpp"
#include "scan_watch.hpp"
#include <behaviortree_cpp/bt_factory.h>
#include <nav2_msgs/action/back_up.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

#include <sys/wait.h>
#include <atomic>
#include <chrono>
#include <filesystem>
#include <iostream>
#include <stdexcept>
#include <thread>

using namespace std::chrono_literals;
using Action = nav2_msgs::action::BackUp;
using Handle = rclcpp_action::ServerGoalHandle<Action>;

void require(bool condition, const char* message) {
  if (!condition) throw std::runtime_error(message);
}

template<class Predicate>
void await(Predicate condition, const char* message) {
  const auto deadline = std::chrono::steady_clock::now() + 5s;
  while (!condition()) {
    require(std::chrono::steady_clock::now() < deadline, message);
    std::this_thread::sleep_for(2ms);
  }
}

void check_permit_lifetime() {
  airport_backup::UUID id{};
  auto other = id;
  other.front() = 1;
  const auto allowed = [](const auto& uuid) {
    airport_backup::CycleLock lock;
    return airport_backup::authorized(lock, uuid);
  };
  airport_backup::Permit permit;
  require(permit.renew(id) && allowed(id), "acknowledged goal missing permit");
  require(!allowed(other), "foreign UUID gained movement");
  {
    airport_backup::CycleLock stalled_owner;
    require(stalled_owner.directory() >= 0, "owner did not acquire cycle lock");
    airport_backup::CycleLock cycle(/* nonblocking = */ true);
    require(cycle.busy() && !airport_backup::authorized(cycle, id),
            "stalled owner blocked server cycle or permitted motion");
    require(permit.renew(id), "normal heartbeat unexpectedly needs global lock");
  }
  std::this_thread::sleep_for(airport_backup::heartbeat_limit + 30ms);
  require(!allowed(id), "stalled BT retained movement permission");
  permit.revoke();
  const pid_t child = fork();
  require(child >= 0, "could not fork permit owner");
  if (child == 0) {
    airport_backup::Permit abandoned;
    _exit(abandoned.renew(id) ? 0 : 1);  // skip the destructor deliberately
  }
  int status = 0;
  require(waitpid(child, &status, 0) == child && WIFEXITED(status) && WEXITSTATUS(status) == 0,
    "child did not acquire permit");
  require(!allowed(id), "dead BT retained movement permission");
}

void check_scan_permission() {
  using airport_backup::scan_permits_backup;
  const rclcpp::Time now(10, 0, RCL_ROS_TIME);
  airport_backup::Scan scan;
  scan.header.stamp = now;
  scan.header.frame_id = "base_scan";
  scan.angle_increment = 2 * M_PI / 360;
  scan.range_min = .01;
  scan.range_max = 20;
  scan.ranges.assign(360, INFINITY);
  require(!scan_permits_backup(nullptr, now), "missing scan permitted backup");
  require(!scan_permits_backup(&scan, now), "clear front permitted backup");
  scan.ranges[0] = .8;
  require(scan_permits_backup(&scan, now), "blocked front and clear rear denied backup");
  scan.ranges[180] = .4;
  require(!scan_permits_backup(&scan, now), "blocked rear permitted backup");
  scan.ranges[180] = NAN;
  require(!scan_permits_backup(&scan, now), "unknown rear permitted backup");
  scan.ranges[180] = INFINITY;
  scan.header.stamp = rclcpp::Time(9, 349999999, RCL_ROS_TIME);
  require(!scan_permits_backup(&scan, now), "stale scan permitted backup");
  scan.header.stamp = rclcpp::Time(10, 1, RCL_ROS_TIME);
  require(!scan_permits_backup(&scan, now), "future scan permitted backup");
  scan.header.stamp = now;
  scan.header.frame_id = "other_scan";
  require(!scan_permits_backup(&scan, now), "wrong scan frame permitted backup");
}

void check_native_stop() {
  using Status = nav2_behaviors::Status;
  for (const auto status : {Status::RUNNING, Status::SUCCEEDED, Status::FAILED}) {
    const auto code = status == Status::FAILED ? Action::Result::TF_ERROR : Action::Result::NONE;
    int stops = 0;
    const auto result = airport_backup::checked_motion(
      [=] { return nav2_behaviors::ResultStatus{status, code}; }, [&] { ++stops; });
    require(stops == (status == Status::FAILED), "native failure did not stop on its motion cycle");
    require(result.status == status && result.error_code == code, "native result changed");
  }
}

int main(int argc, char** argv) {
  if (argc != 2) return 2;
  char directory[] = "/tmp/moveit-guard-test-XXXXXX";
  require(mkdtemp(directory), "could not create test directory");
  setenv("MOVEIT_AIRPORT_BACKUP_PERMITS", directory, 1);
  check_permit_lifetime();
  check_scan_permission();
  check_native_stop();
  rclcpp::init(argc, argv);
  const auto ns = std::string("/moveit_guard_test_") + std::to_string(getpid());
  auto server_node = std::make_shared<rclcpp::Node>("server", ns);
  auto client = std::make_shared<rclcpp::Node>("client", ns);
  std::atomic<bool> requested{false}, accept{false}, accepted{false};
  std::atomic<int> permitted_cycles{0};
  std::shared_ptr<Handle> active;
  auto server = rclcpp_action::create_server<Action>(server_node, "backup",
    [&](const auto&, const auto&) {
      requested = true;
      // Release only when the test has halted / timed out the BT.
      await([&] { return accept.load(); }, "test server was never released");
      return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
    },
    [](const auto&) { return rclcpp_action::CancelResponse::ACCEPT; },
    [&](const auto& handle) { active = handle; accepted = true; });
  auto timer = server_node->create_wall_timer(5ms, [&] {
    if (!active) return;
    if (active->is_canceling()) {
      active->canceled(std::make_shared<Action::Result>());
      active.reset();
      return;
    }
    airport_backup::CycleLock lock;
    if (airport_backup::authorized(lock, active->get_goal_id())) ++permitted_cycles;
  });
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(server_node);
  std::thread worker([&] { executor.spin(); });
  int outcome = 0;
  try {
    BT::BehaviorTreeFactory factory;
    factory.registerFromPlugin(argv[1]);
    auto bb = BT::Blackboard::create();
    bb->set("node", client);
    bb->set("bt_loop_duration", 10ms);
    bb->set("server_timeout", 120ms);
    bb->set("cancel_timeout", 100ms);
    bb->set("wait_for_service_timeout", 5000ms);
    auto tree = factory.createTreeFromText(R"(
      <root BTCPP_format="4"><BehaviorTree ID="check">
        <AirportGuardedBackUp backup_dist="0.15" backup_speed="0.06" time_allowance="5"/>
      </BehaviorTree></root>)", bb);
    for (bool halt_before_ack : {true, false}) {
      requested = accepted = accept = false;
      require(tree.tickExactlyOnce() == BT::NodeStatus::RUNNING, "missing pending action");
      await([&] { return requested.load(); }, "goal request missing");
      if (halt_before_ack) {
        tree.haltTree();
      } else {
        std::this_thread::sleep_for(150ms);
        require(tree.tickExactlyOnce() == BT::NodeStatus::FAILURE, "expected ack timeout");
      }
      accept = true;
      await([&] { return accepted.load(); }, "server did not accept late goal");
      std::this_thread::sleep_for(100ms);
      require(permitted_cycles == 0, "late accepted goal obtained a motion permit");
    }
    // Positive control: permit the actual acknowledged UUID, then revoke it.
    requested = accepted = false;
    await([&] {
      require(tree.tickExactlyOnce() == BT::NodeStatus::RUNNING, "unexpected action result");
      return permitted_cycles.load() > 0;
    }, "acknowledged goal never permitted");
    tree.haltTree();
    const int stopped = permitted_cycles;
    std::this_thread::sleep_for(100ms);
    require(permitted_cycles == stopped, "new movement after halt");
    std::cout << "Delayed acceptance after halt and timeout: zero authorized cycles. "
              << "Acknowledged goal moved only while permitted.\n";
  } catch (const std::exception& exc) {
    std::cerr << exc.what() << '\n';
    outcome = 1;
  }
  accept = true;
  executor.cancel();
  worker.join();
  rclcpp::shutdown();
  std::filesystem::remove_all(directory);
  return outcome;
}
