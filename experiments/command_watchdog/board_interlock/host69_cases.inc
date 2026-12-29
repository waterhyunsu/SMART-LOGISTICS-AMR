// Host-only bridge from #69's decision and byte encoding to the patched
// Waffle callbacks. No sockets, devices, real clock or automatic reapproval.
#include "../continuous/approval.hpp"
#include "../continuous/driver_cycle.hpp"

namespace host69 {
using namespace moveit_guard::continuous;
constexpr int64_t ms = 1000000;
const Binding sources{Goal{1}, Gid(24, 's'), {Gid(16, 'r'), Gid(16, 'w'),
                      Gid(16, 'i'), Gid(16, 'o')}, Gid(16, 'l'), Gid(16, 'n')};
const LegPlan plan{sources.goal, Goal{2}, "mock", .75};

moveit_guard::Time clock() {
  return {(now + 2000) * ms, (now + 1000000) * ms};
}

struct Board {
  std::atomic<bool> guard_fault{false};
  static inline int32_t linear, angular;
  static inline bool accepted;
  unsigned denials = 0;

  template<class Select> bool write_guarded(Select select) {
    uint8_t packet[24]{};
    select(packet);
    std::memcpy(&linear, packet, 4);
    std::memcpy(&angular, packet + 20, 4);
    for (int i = 4; i < 20; ++i) assert(!packet[i]);
    step(now, [] {
      accepted = write_axis(ADDR_CMD_VEL_LINEAR_X, linear);
      if (accepted) accepted = write_axis(ADDR_CMD_VEL_ANGULAR_Z, angular);
    });
    if (!accepted) {
      assert(linear == 3 && !angular);  // The fault is rejection of motion.
      ++denials;
    }
    ++now;  // Synthetic SDK response latency.
    return accepted;
  }
};

// The heartbeat is modelled after sdk_leg.hpp: never before a validated
// manual event and a successful guarded write. It is not a board grant.
struct Trial {
  Board board;
  LegApproval approval{plan};
  DriverCycle driver{sources, plan};

  bool tick(unsigned seq, bool move = false) {
    now = seq * 40;
    const auto t = clock();
    const auto stamp = t.wall - ms;
    Input in;
    in.sources = sources;
    in.publishers = 1;
    in.active = in.unique_sensors = in.watchdog_ok = in.interlocks_ok = true;
    in.clearance_ok = in.localized = in.board_ok = in.torque_on = true;
    in.buttons_clear = in.telemetry_ok = true;
    in.voltage_cv = 1200;
    in.plan = PlanSample{plan.goal_id, plan.plan_id, plan.revision, t.mono - ms, plan.planned_m};
    in.sample = Sample{t.mono - ms, now, stamp, stamp, stamp};
    in.scan = Scan{stamp, true, 0};
    in.command = Twist{sources.goal, sources.sender, sources.navigator, stamp, move ? .03 : 0., 0.};
    if (seq == 6) in.manual = Approval{plan.goal_id, t.mono - ms, plan.plan_id};
    approval.check(in, t.mono, false);
    if (!driver.poll(board, [&] {return in;}, clock)) return false;
    assert(driver.written().linear == (move ? 3 : 0));
    if (approval.granted()) {
      assert(driver.can_heartbeat(clock()));
      ++control_items.heart_beat;
      step(now);
    }
    return true;
  }

  void expect_denial(unsigned seq) {
    const auto before = control_items.heart_beat;
    assert(!tick(seq, true));
    assert(board.denials == 1 && board.guard_fault.load());
    assert(control_items.heart_beat == before);
    assert_locked();
    assert(!motor_driver.motion_attempts);
  }
};

void check(const std::string &test) {
  Trial trial;
  for (unsigned seq = 1; seq <= 5; ++seq) {
    assert(trial.tick(seq));
    assert(!control_items.heart_beat && !control_items.is_connect_ros2_node);
    assert_locked();
  }
  assert(trial.tick(6));  // Host approval; this zero preceded the first heartbeat.
  assert(control_items.heart_beat == 1 && !stopped.sent);
  assert(trial.tick(7));  // First zero on the live link.
  assert(stopped.sent && !stopped.samples && trial.driver.state() == State::ready);
  assert_locked();
  sample(300);
  assert(!request_wheel_review());
  if (test == "short") {
    trial.expect_denial(8);
    return;
  }

  assert(trial.tick(8));
  const WheelReading wheel{true, 0, 0, 0};
  observe_wheels(now, wheel, wheel);
  sample(340);
  assert(!request_wheel_review());
  assert(trial.tick(9));
  observe_wheels(now, wheel, {test != "lost_sample", 0, 0, 0});
  const auto review = request_wheel_review();
  assert_locked();
  if (test == "lost_sample") {
    assert(!review);
    trial.expect_denial(10);
    return;
  }
  assert(review && !motor_driver.motion_attempts);
  if (test == "no_local_event") {
    trial.expect_denial(10);
    return;
  }
  if (test == "no_independent_stop") {
    assert(!approve_wheels_locally(review, false));
    trial.expect_denial(10);
    return;
  }
  if (test == "expired_review") {
    assert(trial.tick(10));
    sample(420);
    assert(trial.tick(11));
    step(461);  // Exactly 100 ms after the review, still sending fresh zeros.
    assert(!approve_wheels_locally(review, true));
    trial.expect_denial(12);
    return;
  }

  // A single, separate simulated local event. Never derive it from host state.
  assert(approve_wheels_locally(review, true));
  assert(!motor_driver.moving && !stopped.post_approval_zero);
  if (test == "missing_post_zero") {
    trial.expect_denial(10);
    return;
  }
  assert(test == "motion_then_loss");
  assert(trial.tick(10) && stopped.post_approval_zero && !motor_driver.moving);
  assert(trial.tick(11, true));
  assert(motor_driver.moving && motor_driver.motion_attempts == 1);
  // Complete host loss. The board loop keeps running without new packets.
  for (uint32_t time = 460; time < 540; time += 20) step(time);
  step(539);
  assert(motor_driver.moving);
  step(540);
  assert_locked();
  assert(!motor_driver.moving && motor_driver.attempted_at == 540);
  step(941);
  assert(!control_items.is_connect_ros2_node);
  step(942);
  ++control_items.heart_beat;
  step(943);
  step(944, zero);
  assert(control_items.is_connect_ros2_node);
  assert(!approve_wheels_locally(review, true));
  step(960, reject_motion);
  assert_locked();
  assert(!motor_driver.moving);
}
}  // namespace host69
