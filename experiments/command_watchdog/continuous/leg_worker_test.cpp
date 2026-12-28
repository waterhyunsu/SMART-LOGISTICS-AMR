// The fixture owns a fresh PTY. No caller-supplied device paths.
// Default socket relay or opt-in staged SDK. Only LegWorker owns writes.
#ifdef MOVEIT_SDK_PTY
#include <unistd.h>
#include "turtlebot3_node/dynamixel_sdk_wrapper.hpp"
#endif
#include "leg_worker.hpp"
#include "local_link.hpp"
#include "ros_input.hpp"
#include <iostream>
#include <poll.h>
#include <sys/socket.h>

using namespace moveit_guard::continuous;
using namespace std::chrono_literals;

namespace {
#define CHECK(expr) do { if (!(expr)) throw std::runtime_error(#expr); } while (false)
const Binding sources{Goal{1}, Gid(16,'v'),
  {Gid(16,'r'), Gid(16,'j'), Gid(16,'i'), Gid(16,'o')}, Gid(16,'l'), Gid(16,'n')};
const LegPlan leg{sources.goal, Goal{2}, "synthetic", 1.2};

#ifdef MOVEIT_SDK_PTY
using TestSDK = robotis::turtlebot3::DynamixelSDKWrapper;
#else
struct TestSDK {
  std::atomic<bool> guard_fault{false};
  std::atomic<bool> block{false}, waiting{false};
  std::mutex serial;
  std::array<uint8_t, 150> image{};

  static bool exchange(const uint8_t * data, size_t length, uint8_t * reply, size_t count) {
    pollfd fd{0, POLLIN, 0};
    return send(0, data, length, MSG_DONTWAIT | MSG_NOSIGNAL) == ssize_t(length) &&
           poll(&fd, 1, 90) == 1 &&
           recv(0, reply, count, MSG_DONTWAIT | MSG_TRUNC) == ssize_t(count);
  }
  template<class Select>
  bool write_guarded(Select select) {
    if (block) {
      waiting = true;
      const auto deadline = std::chrono::steady_clock::now() + 1s;
      while (block && std::chrono::steady_clock::now() < deadline) std::this_thread::sleep_for(1ms);
    }
    std::lock_guard<std::mutex> lock(serial);
    uint8_t data[24]{}, ack{};
    select(data);
    const bool ok = exchange(data, sizeof(data), &ack, 1) && ack == 1;
    if (!ok) guard_fault = true;
    return ok;
  }
  void read_data_set() {
    std::lock_guard<std::mutex> lock(serial);
    const uint8_t request = 'r';
    if (!exchange(&request, 1, image.data()+10, 140)) guard_fault = true;
  }
  template<typename T>
  T get_data_from_device(uint16_t offset, uint16_t width) {
    CHECK(width == sizeof(T) && offset >= 10 && offset+width <= int(image.size()));
    T result;
    std::memcpy(&result, image.data()+offset, width);
    return result;
  }
};

#endif

Input observe(TestSDK & sdk, int seq, bool active) {
  const auto t = local_time();
  sdk.read_data_set();
  const ros_input::OpenCRFrame frame(sdk, t.mono, t.wall);
  // Only the board registers come from the PTY. Other observations are
  // fabricated for this fixture without any ROS initialization.
  sensor_msgs::msg::JointState joints;
  sensor_msgs::msg::Imu imu;
  nav_msgs::msg::Odometry odom;
  joints.header.frame_id = "base_link";
  joints.header.stamp.sec = t.wall / 1000000000;
  joints.header.stamp.nanosec = t.wall % 1000000000;
  joints.name = {"wheel_left_joint", "wheel_right_joint"};
  for (int i : {0, 1}) {
    joints.velocity.push_back(.229*.0034557519189487725 * sdk.get_data_from_device<int32_t>(128+4*i, 4));
    joints.position.push_back(sdk.get_data_from_device<int32_t>(136+4*i, 4) * 2*std::acos(-1.)/4096);
  }
  imu.header.frame_id = "imu_link";
  odom.header.frame_id = "odom";
  imu.header.stamp = odom.header.stamp = joints.header.stamp;
  odom.child_frame_id = "base_footprint";
  imu.orientation.w = odom.pose.pose.orientation.w = 1;
  odom.pose.pose.position.x = .033 * (joints.position[0] + joints.position[1]) / 2;

  Input input;
  frame.match(input, joints, imu, odom);
  input.sources = sources;
  input.publishers = 1;
  input.unique_sensors = input.telemetry_ok = input.localized = input.watchdog_ok = true;
  input.clearance_ok = input.interlocks_ok = true;
  input.active = active;
  input.scan = Scan{t.wall, true, 0};
  if (active) {
    input.plan = PlanSample{leg.goal_id, leg.plan_id, leg.revision, t.mono,
                            leg.planned_m - input.sample->x};
    input.command = Twist{leg.goal_id, sources.sender, sources.navigator, t.wall,
                          seq < 8 ? 0. : .03, seq < 8 ? 0. : (seq%20 < 10 ? .04 : -.04)};
    if (seq == 6) input.manual = Approval{leg.goal_id, t.mono, leg.plan_id};
  }
  return input;
}

template<class Predicate>
void wait_until(Predicate predicate) {
  const auto end = std::chrono::steady_clock::now() + 1s;
  while (!predicate()) {
    CHECK(std::chrono::steady_clock::now() < end);
    std::this_thread::sleep_for(1ms);
  }
}

void check_receipt(const std::optional<Receipt> & r, uint64_t seq) {
  if (r && r->stop.state == StopState::fault) {
    const auto now = local_time().mono;
    auto age = [now](int64_t stamp) {return stamp ? (now - stamp) / 1000000 : -1;};
    std::cerr << "receipt fault seq=" << seq << " checked=" << r->sequence
              << " reason=" << static_cast<int>(r->reason)
              << " read_age_ms=" << age(r->stop.last_read_at)
              << " ack_age_ms=" << age(r->stop.checked_at) << '\n';
    throw std::runtime_error("faulted receipt");
  }
}

void trial(TestSDK & sdk, const std::string & mode) {
  auto latest = observe(sdk, 1, true);
  if (mode == "stale-first") latest.sample->read_at -= 180000000;
  LegWorker<TestSDK> driver(sdk, sources, leg, latest);
  const auto locked = [&] {
    auto r = driver.receipt();
    return sdk.guard_fault && r && r->stop.state == StopState::fault;
  };
  if (mode == "stale-first") {
    wait_until(locked);
    CHECK(!driver.healthy() && !driver.submit(2, latest));
    return;
  }
  auto accepted = [&](uint64_t seq) {
    std::optional<Receipt> r;
    wait_until([&] {
      r = driver.receipt();
      check_receipt(r, seq);
      return r && r->sequence == seq;
    });
    return r;
  };
  accepted(1);
  int seq = 1;
  const int moving_until = mode == "normal" ? 63 : 10;
  while (seq < moving_until) {
    std::this_thread::sleep_for(20ms);
    ++seq;
    latest = observe(sdk, seq, true);
    CHECK(driver.submit(seq, latest));
    accepted(seq);
  }
  wait_until([&] {return driver.healthy();});
  if (mode == "close") return;
#ifndef MOVEIT_SDK_PTY
  if (mode == "busy" || mode == "cancel-wait") {
    std::this_thread::sleep_for(20ms);
    sdk.block = true;
    latest = observe(sdk, seq+1, true);
    CHECK(driver.submit(seq+1, latest));
    wait_until([&] {return sdk.waiting.load();});
    CHECK(!driver.receipt() && !driver.healthy());
    if (mode == "busy") CHECK(!driver.submit(seq+2, latest));
    else driver.revoke();
    sdk.block = false;
  } else
#endif
  if (mode == "missing" || mode == "cached") {
    std::this_thread::sleep_for(20ms);
    auto next = observe(sdk, seq+1, true);
    if (mode == "missing") next.sample.reset();
    else next.sample = latest.sample;
    CHECK(driver.submit(seq+1, next) == (mode == "cached"));
  } else if (mode == "gap") {
    CHECK(!driver.submit(seq+2, observe(sdk, seq+2, true)));
  } else if (mode == "interlock") {
    std::this_thread::sleep_for(20ms);
    try {
      observe(sdk, seq+1, true);
      CHECK(false);
    } catch (const std::invalid_argument &) {
      driver.invalidate();
    }
  } else if (mode != "silence") {
    driver.revoke();  // No further input until the independent write.
    if (mode != "ack-loss") {
      wait_until([&] {
        auto r = driver.receipt();
        check_receipt(r, seq);
        return r && r->stop.zero_ack_at > 0;
      });
      for (int i = 0; i < 4; ++i) {
        std::this_thread::sleep_for(20ms);
        ++seq;
        CHECK(driver.submit(seq, observe(sdk, seq, false)));
        const auto r = accepted(seq);
        CHECK(r && r->stop.goal == leg.goal_id && r->stop.navigator == sources.navigator);
        CHECK(r->leg.plan_id == leg.plan_id && r->leg.revision == leg.revision);
        CHECK(r->stop.state == (i == 3 ? StopState::confirmed : StopState::pending));
      }
      if (mode == "normal") return;
      CHECK(mode == "late");
      CHECK(driver.submit(seq+1, observe(sdk, seq+1, true)));
    }
  }
  wait_until(locked);
  CHECK(!driver.healthy() && !driver.submit(seq+1, Input{}));
}
}  // namespace

int main(int argc, char **argv) {
#ifdef MOVEIT_SDK_PTY
  const char * name = ttyname(STDIN_FILENO);
  if (argc != 2 || !name || std::string(name).rfind("/dev/pts/", 0) != 0) return 2;
#else
  int type = 0, family = 0;
  socklen_t size = sizeof(int);
  if (argc != 2 || getsockopt(0, SOL_SOCKET, SO_TYPE, &type, &size) || type != SOCK_SEQPACKET ||
      getsockopt(0, SOL_SOCKET, SO_DOMAIN, &family, &size) || family != AF_UNIX) return 2;
#endif
  try {
#ifdef MOVEIT_SDK_PTY
    TestSDK sdk({name, 200, 1000000, 2.0f});
    sdk.init_read_memory(10, 172);
#else
    TestSDK sdk;
#endif
    if (std::string(argv[1]) == "link") {
      return serve_leg(1, "BENCH", sdk, sources, leg, [&](uint64_t seq, bool stopping) {
        return observe(sdk, seq, !stopping);
      }) ? 0 : 3;
    }
    trial(sdk, argv[1]);
    CHECK(sdk.guard_fault == (std::string(argv[1]) != "normal"));
    return 0;
  } catch (const std::exception & ex) {
    std::cerr << ex.what() << '\n';
    return 1;
  }
}
