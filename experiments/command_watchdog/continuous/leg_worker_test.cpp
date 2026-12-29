// The fixture owns a fresh PTY. No caller-supplied device paths.
// Default socket relay or opt-in staged SDK. Only LegWorker owns writes.
#ifdef MOVEIT_SDK_PTY
#include <unistd.h>
#include "turtlebot3_node/dynamixel_sdk_wrapper.hpp"
#endif
#include "leg_worker.hpp"
#include "local_link.hpp"
#include "sdk_leg.hpp"
#include <exception>
#include <iostream>
#include <poll.h>
#include <sys/socket.h>

using namespace moveit_guard::continuous;
using namespace std::chrono_literals;

namespace {
#define CHECK(expr) do { if (!(expr)) throw std::runtime_error(#expr); } while (false)
Binding sources{Goal{1}, Gid(16,'v'),
  {Gid(16,'r'), Gid(16,'j'), Gid(16,'i'), Gid(16,'o')}, Gid(16,'l'), Gid(16,'n')};
LegPlan leg{sources.goal, Goal{2}, "synthetic", 1.2};

#ifdef MOVEIT_SDK_PTY
using BaseSDK = robotis::turtlebot3::DynamixelSDKWrapper;
struct TestSDK : BaseSDK {
  using BaseSDK::BaseSDK;
  // Written by the sole writer and inspected only after LegWorker joined.
  // Keep earlier transactions even if the last write is a fallback zero.
  struct Span {
    int64_t start=0, selected=0, decided=0, returned=0;
    bool ok=false;
  };
  std::array<Span, 4> recent{};
  size_t writes=0;
  template<class Select>
  bool write_guarded(Select select) {
    auto & s = recent[writes++ % recent.size()];
    s = {};
    s.start = local_time().mono;
    s.ok = BaseSDK::write_guarded([&](uint8_t * data) {
      s.selected = local_time().mono;
      select(data);
      s.decided = local_time().mono;
    });
    s.returned = local_time().mono;
    return s.ok;
  }
  ~TestSDK() {
    if (!std::uncaught_exceptions()) return;
    for (size_t i=writes-std::min(writes,recent.size()); i<writes; ++i) {
      const auto & s = recent[i % recent.size()];
      std::cerr << "write=" << i+1 << " start_ns=" << s.start
                << " selected_ns=" << s.selected << " decided_ns=" << s.decided
                << " returned_ns=" << s.returned << " ok=" << s.ok << '\n';
    }
  }
};
#else
struct TestSDK {
  std::atomic<bool> guard_fault{false};
  std::atomic<bool> block{false}, waiting{false};
  std::mutex serial;
  std::array<uint8_t, 174> image{};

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
  // Socket-only test double has no board lease transport. Fail closed.
  template<class F> void heartbeat_if(F, uint8_t) {guard_fault=true;}
#ifdef MOVEIT_MOTOR_TIMER
  template<class F> bool echo_if(F, uint32_t) {guard_fault=true; return false;}
#endif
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

// Memory-only release test. No SDK, DDS, PTY or physical outputs. The fixture
// provides five idle and two approved zero ticks, then a stop sample per read.
struct LeaseSDK : TestSDK {
  int reads=0, beats=0, fault_zeros=0;
  std::string scenario;
  explicit LeaseSDK(const std::string & name) : scenario(name) {
    const int32_t voltage=1220;
    std::memcpy(image.data()+42,&voltage,sizeof(voltage));
    image[148]=image[149]=1;
    const uint32_t phase=WheelStatus::locked;
    std::memcpy(image.data()+WheelStatus::phase_addr,&phase,sizeof(phase));
  }
  void read_data_set() {
    const uint32_t stamp=20*++reads;
    std::memcpy(image.data()+10,&stamp,sizeof(stamp));
    if (scenario=="zero") {
      const uint32_t phase=reads==8 ? WheelStatus::approved : reads==9 ? WheelStatus::ready :
                           reads==10 ? WheelStatus::commanded : WheelStatus::locked;
      const uint32_t event=phase==WheelStatus::locked ? 0 : 42;
      std::memcpy(image.data()+WheelStatus::phase_addr,&phase,sizeof(phase));
      std::memcpy(image.data()+WheelStatus::event_addr,&event,sizeof(event));
      if (reads==34) image[15]=0;
      return;
    }
    // The last heartbeat follows read 7. Drop the link at 500 ms,
    // unless we are testing premature loss or a permanently high bit.
    if (reads==10 && scenario=="early") image[15]=0;
    if (reads==32 && scenario!="stuck") image[15]=0;
    if (reads==33 && scenario=="reconnect") image[15]=1;
  }
  template<class F> void heartbeat_if(F allow, uint8_t counter) {
    if (allow()) {
      CHECK(reads==6+beats);
      ++beats;
      image[19]=counter;
      image[15]=1;
    }
  }
  template<class Select> bool write_guarded(Select select) {
    std::array<uint8_t,24> data{};
    select(data.data());
    if (scenario=="zero" && reads==9) {
      CHECK(data[0]==3 && data[20]==4);
      return true;  // Memory image only, no transport or physical device.
    }
    CHECK(std::all_of(data.begin(),data.end(),[](uint8_t byte){return !byte;}));
    if (guard_fault) ++fault_zeros;
    return true;
  }
};

#endif

Input synthetic(ros_input::NavFrame & receiver, const ros_input::BoardRead & board,
                int seq, bool active, const std::string & fault = "", int first_motion = 8) {
  const moveit_guard::Time t{board.read_at, board.stamp};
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
    joints.velocity.push_back(.229*.0034557519189487725 * board.velocity[i]);
    joints.position.push_back(board.ticks[i] * 2.*std::acos(-1.)/4096);
  }
  imu.header.frame_id = "imu_link";
  odom.header.frame_id = "odom";
  imu.header.stamp = odom.header.stamp = joints.header.stamp;
  odom.child_frame_id = "base_footprint";
  imu.orientation.w = odom.pose.pose.orientation.w = 1;
  odom.pose.pose.position.x = .033 * (joints.position[0] + joints.position[1]) / 2;

  // PTY only. One process per leg, starting at its nominal pose.
  // In the split case the outbound leg finishes facing the original HOME.
  const bool split_out = leg.goal_id == Goal{5};
  const bool split_back = leg.goal_id == Goal{7};
  const bool returning = leg.goal_id == Goal{3};
  const double pi = std::acos(-1.);
  const double travel = odom.pose.pose.position.x;
  const double yaw = (split_back ? pi : 0.) + .033 * (joints.position[1] - joints.position[0]) / .287;
  if (returning || split_out || split_back) {
    static double previous = 0, x = split_out ? 0. : .75, y = 0;
    x += (travel-previous)*std::cos(yaw);
    y += (travel-previous)*std::sin(yaw);
    previous = travel;
    odom.pose.pose.position.x = x;
    odom.pose.pose.position.y = y;
    imu.orientation.z = odom.pose.pose.orientation.z = std::sin(yaw/2);
    imu.orientation.w = odom.pose.pose.orientation.w = std::cos(yaw/2);
  }

  auto origin = [](char id) {
    rmw_gid_t from{};
    std::fill_n(from.data, sizeof(from.data), id);
    return from;
  };
  auto & feedback = receiver.feedback();
  feedback.joints(joints, origin('j'));
  feedback.raw(imu, origin('r'));
  feedback.odometry(odom, origin('o'));
  feedback.corrected(imu, origin('i'));
  sensor_msgs::msg::LaserScan laser;
  laser.header = joints.header;
  laser.header.frame_id = "base_scan";
  laser.angle_increment = 2 * std::acos(-1.) / 360;
  laser.angle_max = 359 * laser.angle_increment;
  laser.range_min = .16f;
  laser.range_max = 6.f;
  laser.ranges.assign(360, 2.f);
  if (fault == "near" || fault == "post") laser.ranges[305] = .155f;
  if (fault == "near") laser.ranges[304] = .25f;
  receiver.laser(laser, fault != "blind", origin('l'));
  Input metadata;
  metadata.sources = sources;
  metadata.publishers = 1;
  metadata.unique_sensors = metadata.localized = metadata.watchdog_ok = true;
  metadata.clearance_ok = metadata.interlocks_ok = true;
  metadata.active = active;
  if (active) {
    using Status = action_msgs::msg::GoalStatus;
    static const auto accepted = joints.header.stamp.sec - 1;
    Status entry;
    entry.status = Status::STATUS_EXECUTING;
    entry.goal_info.goal_id.uuid = leg.goal_id;
    entry.goal_info.stamp.sec = accepted;
    ros_input::GoalEvidence proof{leg.goal_id, sources.navigator, origin('n'), action_msgs::msg::GoalStatusArray{}};
    proof.status.status_list.push_back(entry);
    geometry_msgs::msg::TwistStamped cmd;
    cmd.header = joints.header;
    cmd.twist.linear.x = seq < first_motion ? 0. : .03;
    cmd.twist.angular.z = seq < first_motion ? 0. : (seq%20 < 10 ? .04 : -.04);
    if (leg.planned_m == .75) cmd.twist.angular.z = 0;
    static bool aligning = false;
    if ((returning || split_out || split_back) && travel >= .75) aligning = true;
    if (seq >= first_motion && ((returning && yaw < pi) || aligning)) {
      cmd.twist.linear.x = 0;
      cmd.twist.angular.z = .10;
    }
    if (fault == "foreign-goal") proof.status.status_list.front().goal_info.goal_id.uuid[0]++;
    receiver.velocity(cmd, proof, origin(fault == "foreign-command" ? 'x' : 'v'));
    if (seq == 6) metadata.manual = Approval{leg.goal_id, t.mono, leg.plan_id};
  }
  return metadata;
}

Input observe(TestSDK & sdk, int seq, bool active, const std::string & fault = "") {
  static ros_input::NavFrame receiver(sources);  // one process per leg
  static int64_t last_read = 0;
  const auto t = local_time();
  const auto prior = std::exchange(last_read, t.mono);
  const bool already_faulted = sdk.guard_fault.load();
  const auto frame = [&] {
    try {
      sdk.read_data_set();
      return ros_input::OpenCRFrame(sdk, t.mono, t.wall);
    } catch (...) {
      const auto failed_at = local_time().mono;
      std::cerr << "read fault seq=" << seq << " prior_fault=" << already_faulted
                << " read_us=" << (failed_at - t.mono) / 1000
                << " window_ns=" << (prior ? prior : t.mono) << ".." << failed_at << '\n';
      throw;
    }
  }();
  receiver.feedback().capture(frame);
  auto metadata = synthetic(receiver, frame.board(), seq, active, fault);
  auto input = receiver.observe(local_time().mono, metadata, !active);
  const auto & ticks = frame.board().ticks;
  const double travel = .033 * (double(ticks[0])+ticks[1]) * std::acos(-1.) / 4096;

  if (active) input.plan = PlanSample{leg.goal_id, leg.plan_id, leg.revision, t.mono,
                                      std::max(0., leg.planned_m - travel)};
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
              << " window_ns=" << r->stop.last_read_at << ".." << now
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
    auto r = driver.wait_receipt(seq, std::chrono::steady_clock::now() + 1s);
    check_receipt(r, seq);
    CHECK(r && r->sequence == seq);
    return r;
  };
  auto previous = accepted(1);
  const auto expired = std::chrono::steady_clock::now();
  CHECK(!driver.wait_receipt(1, expired));
  CHECK(!driver.wait_receipt(2, expired + 1s));
  int seq = 1;
  const int moving_until = mode == "normal" ? 63 : 10;
  const bool straight = leg.planned_m == .75;
  auto pending = [&] {
    if (!straight) return seq < moving_until;
    if (mode == "out75") return latest.sample->x < .75;
    if (mode == "split-out75")
      // The two encoder positions round separately during the half-turn.
      // Do not demand exact X again after crossing into the alignment phase.
      return std::hypot(latest.sample->x - .75, latest.sample->y) >= .005 ||
             std::abs(latest.sample->yaw) < std::acos(-1.) - .005;
    return latest.sample->x > .002 || std::abs(latest.sample->yaw) > .005;
  };
  while (pending()) {
    CHECK(seq < 4800);
    // Budget the read, write and receipt inside the 20 ms sample period.
    // Rebase each tick on its actual read start. Never send catch-up frames.
    using Clock = std::chrono::steady_clock;
    const auto read = Clock::time_point(std::chrono::nanoseconds(latest.sample->read_at));
    std::this_thread::sleep_until(read + 20ms);
    ++seq;
    const auto wake = local_time().mono;
    try {
      latest = observe(sdk, seq, true);
      CHECK(driver.submit(seq, latest));
      previous = accepted(seq);
    } catch (...) {
      const auto now = local_time().mono;
      const auto & last = previous->stop;
      std::cerr << "cycle_fail seq=" << seq << " last_checked=" << previous->sequence
                << " wake_age_us=" << (wake - last.last_read_at) / 1000
                << " ack_age_us=" << (now - last.checked_at) / 1000
                << " cycle_ns=" << last.last_read_at << ".." << now << '\n';
      throw;
    }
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
    auto timed_out = driver.wait_receipt(seq+1, std::chrono::steady_clock::now() + 2ms);
    if (timed_out) sdk.block = false;
    CHECK(!timed_out);
    if (mode == "busy") CHECK(!driver.submit(seq+2, latest));
    else driver.revoke();
    sdk.block = false;
  } else
#endif
  if (mode == "post" || mode == "near" || mode == "blind") {
    std::this_thread::sleep_for(20ms);
    CHECK(driver.submit(seq+1, observe(sdk, seq+1, true, mode)));
    wait_until(locked);
    auto receipt = driver.receipt();
    CHECK(receipt && receipt->reason == (mode == "post" ? Reason::post_unverified : Reason::obstacle));
  } else if (mode == "missing" || mode == "cached") {
    std::this_thread::sleep_for(20ms);
    auto next = observe(sdk, seq+1, true);
    if (mode == "missing") next.sample.reset();
    else next.sample = latest.sample;
    CHECK(driver.submit(seq+1, next) == (mode == "cached"));
  } else if (mode == "gap") {
    // A signalled ACK may arrive in the same OpenCR millisecond. Inject
    // the sequence gap on a fresh board tick, not a duplicate timestamp.
    std::this_thread::sleep_for(20ms);
    CHECK(!driver.submit(seq+2, observe(sdk, seq+2, true)));
  } else if (mode == "interlock" || mode == "foreign-command" || mode == "foreign-goal") {
    std::this_thread::sleep_for(20ms);
    try {
      observe(sdk, seq+1, true, mode);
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
      if (straight) {
        if (mode == "out75") CHECK(latest.sample->x >= .75 && latest.sample->x < .755);
        else if (mode == "split-out75") {
          CHECK(std::hypot(latest.sample->x - .75, latest.sample->y) < .005);
          CHECK(std::abs(latest.sample->yaw) >= std::acos(-1.) - .005);
        } else CHECK(std::hypot(latest.sample->x, latest.sample->y) < .01 &&
                   std::abs(latest.sample->yaw) <= .005);
        return;
      }
      if (mode == "normal") return;
      CHECK(mode == "late" || mode == "late-nav");
      // Isolate stale input rejection from duplicate board timestamps.
      std::this_thread::sleep_for(20ms);
      if (mode == "late") {
        // Exercise the writer independently of the receiver's earlier latch.
        auto stale = observe(sdk, seq+1, false);
        stale.active = true;
        stale.command = latest.command;
        CHECK(driver.submit(seq+1, stale));
      } else try {
        observe(sdk, seq+1, true);
        CHECK(false);
      } catch (const std::invalid_argument &) {
        driver.invalidate();
      }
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
#ifdef MOVEIT_MOTOR_TIMER
    const std::string scenario(argv[1]);
    if (scenario.rfind("echo-",0)==0) {
      // PTY only. These synthetic inputs never open a device or a ROS graph.
      const bool bench=scenario=="echo-bench";
      FieldCheck verify;
      if (!bench) verify=[](const std::string & op,uint64_t) {return op=="preflight" ? "ready" : "";};
      return serve_sdk_leg(1,bench ? "BENCH" : "REAL",sdk,sources,leg,
        [&](auto & receiver, const auto & board, uint64_t seq, bool stopping) {
          auto metadata=synthetic(receiver,board,seq,!stopping,"",scenario=="echo-early" ? 8 : 10);
          if (scenario=="echo-unapproved") metadata.manual.reset();
          return metadata;
        },std::move(verify)) ? 0 : 3;
    }
#endif
#else
    const std::string test(argv[1]);
    if (test.rfind("lease-",0)==0) {
      LeaseSDK board(test.substr(6));
      const bool bench=board.scenario=="bench";
      FieldCheck verify;
      if (!bench) verify=[](const std::string & op,uint64_t) {return op=="preflight" ? "ready" : "";};
      const bool ok=serve_sdk_leg(0,bench ? "BENCH" : "REAL",board,sources,leg,
        [&](auto & receiver, const auto & frame, uint64_t seq, bool stopping) {
          const int motion=board.scenario=="zero" ? (seq==9 ? 9 : 11) : 8;
          return synthetic(receiver,frame,seq,!stopping,"",motion);
        },std::move(verify));
      CHECK(board.beats==(board.scenario=="unapproved" ? 0 : board.scenario=="zero" ? 4 : 2));
      CHECK(board.guard_fault.load()==!ok);
      CHECK(board.fault_zeros==(ok ? 0 : 1));
      return ok ? 0 : 3;
    }
    TestSDK sdk;
#endif
    const bool slow = std::string(argv[1]) == "slow-link";
    if (std::string(argv[1]) == "link" || slow) {
      return serve_sdk_leg(1, "BENCH", sdk, sources, leg,
        [slow](auto & receiver, const auto & board, uint64_t seq, bool stopping) {
          if (slow && seq == 11) std::this_thread::sleep_for(68ms);
          return synthetic(receiver, board, seq, !stopping);
      }) ? 0 : 3;
    }
    const std::string route(argv[1]);
    if (route == "out75" || route == "back75" || route == "split-out75" || route == "split-back75") {
      if (route == "split-out75" || route == "split-back75") {
        const bool out = route == "split-out75";
        sources.goal = leg.goal_id = out ? Goal{5} : Goal{7};
        leg.plan_id = out ? Goal{6} : Goal{8};
      } else if (route == "back75") {
        sources.goal = leg.goal_id = Goal{3};
        leg.plan_id = Goal{4};
      }
      leg.planned_m = .75;
      trial(sdk, argv[1]);
      CHECK(!sdk.guard_fault);
      return 0;
    }
    trial(sdk, argv[1]);
    CHECK(sdk.guard_fault == (std::string(argv[1]) != "normal"));
    return 0;
  } catch (const std::exception & ex) {
    std::cerr << ex.what() << '\n';
    return 1;
  }
}
