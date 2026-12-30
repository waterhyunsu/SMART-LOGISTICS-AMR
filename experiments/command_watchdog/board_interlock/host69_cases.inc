// Host-only bridge from #69's decision and byte encoding to the patched
// Waffle callbacks. No sockets, devices, real clock or automatic reapproval.
#include "../continuous/approval.hpp"
#include "../continuous/driver_cycle.hpp"
#include "../continuous/board_grant.hpp"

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
#ifdef TIMER69
  static inline bool valid_echo;
  unsigned echoes = 0;
  std::string fault;
  template<class Healthy> bool echo_if(Healthy healthy, uint32_t event) {
    if (!healthy() || fault=="missing_echo") return false;
    ++echoes;
    if (fault=="echo_ack_loss") port_dxl_slave.tx_ok=false;
    wheel_echo_word = event + (fault=="altered_echo");
    step(now+1, [] {
      uint8_t error=0;
      dxl_slave_write_callback_func(WheelStatus::echo_addr, error, nullptr);
      valid_echo=!error;
    });
    return valid_echo && fault!="echo_ack_loss";
  }
#endif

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

  BoardGrant grant;
  bool guarded = false, beat_sent = false;
  std::optional<WheelStatus> injected;
  WheelStatus observed{};
  int64_t old_stamp = 0;

  Input inputs() {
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
    return in;
  }

  bool tick(unsigned seq, bool move = false) {
    now = seq * 40;
    auto in = inputs();
    const auto t = clock();
    in.command = Twist{sources.goal, sources.sender, sources.navigator, t.wall-ms, move ? .03 : 0., 0.};
    if (seq == 6) in.manual = Approval{plan.goal_id, t.mono - ms, plan.plan_id};
    approval.check(in, t.mono, false);
    if (guarded) {
      publish_wheel_status();
      read_status();
      if (old_stamp) in.command->stamp = old_stamp;
      try {
        observed = injected.value_or(wheel_status);
        grant.check(observed, beat_sent, in, t.mono, false, false);
      } catch (const std::invalid_argument &) {
        driver.abort(board, Reason::interlock);
        return false;
      }
    }
    if (!driver.poll(board, [&] {return in;}, clock)) return false;
    assert(driver.written().linear == (move ? 3 : 0));
    if (approval.granted()) {
      assert(driver.can_heartbeat(clock()));
      // The real loop checks the link BEFORE processPacket changes the
      // heartbeat. The first change while disconnected is not a grant.
      step(now, [] { ++control_items.heart_beat; });
      if (!beat_sent) assert(!control_items.is_connect_ros2_node && !stopped.linked);
      step(now + 1);  // Next board loop recognizes the new counter.
      beat_sent = true;
      if (guarded) grant.acknowledged(clock().wall);
#ifdef TIMER69
      if (!grant.echo_if(board,[&]{return !driver.written().linear && !driver.written().angular;}))
        return false;
#endif
    }
    return true;
  }

  void stop(bool moved, bool stuck) {
    const auto start = now;
    driver.revoke();
    const auto before = control_items.heart_beat;
    const auto prior = wheel_status;
    bool confirmed = false;
    for (unsigned i = 0; i <= 10; ++i) {
      now = start + 4 + 10*i;
      auto in = inputs();
      in.active = false;
      in.plan.reset();
      approval.check(in, clock().mono, true);
      publish_wheel_status();
      read_status();
      if (!i) assert(wheel_status.phase == (moved ? WheelStatus::commanded : WheelStatus::ready));
      try {
        grant.check(stuck ? prior : wheel_status, beat_sent, in, clock().mono, true, confirmed);
      } catch (const std::invalid_argument &) {
        assert(stuck && confirmed && i == (moved ? 5u : 10u));
        return;
      }
      assert(!driver.poll(board, [&] { return in; }, clock));
      assert(!Board::linear && !Board::angular && driver.reason() == Reason::stop);
      assert(control_items.heart_beat == before);
      confirmed = driver.stop_report(clock()).state == StopState::confirmed;
      assert(confirmed == (i >= 4));
      if (!moved && i == 5) assert(wheel_status.phase == WheelStatus::ready);
    }
    assert(!stuck && !motor_driver.moving && !board.guard_fault.load());
    assert_locked();
  }

  void expect_veto(unsigned seq, bool motion = true) {
    const auto before = control_items.heart_beat;
    const auto attempts = motor_driver.motion_attempts;
    assert(!tick(seq, motion));
    assert(board.denials == 0 && board.guard_fault.load());  // Host veto, not board rejection.
    assert(control_items.heart_beat == before);
    assert(motor_driver.motion_attempts == attempts);
    assert(!Board::linear && !Board::angular);
    step(now + 100);
    assert_locked();
    assert(!motor_driver.moving);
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
  trial.guarded = test.find("gate_") == 0;
  for (unsigned seq = 1; seq <= 5; ++seq) {
    assert(trial.tick(seq));
    assert(!control_items.heart_beat && !control_items.is_connect_ros2_node);
    assert_locked();
  }
  if (test == "gate_stock" || test == "gate_foreign") {
    trial.injected = test == "gate_stock" ? WheelStatus{} : WheelStatus{WheelStatus::approved, 1};
    trial.expect_veto(6, false);
    return;
  }
  assert(trial.tick(6));  // Host approval; this zero preceded the first heartbeat.
  assert(control_items.heart_beat == 1 && control_items.is_connect_ros2_node);
  assert(!stopped.linked && !stopped.sent);
  if (test == "gate_before_linked_zero") {
    trial.injected = WheelStatus{WheelStatus::approved, 1};
    trial.expect_veto(7, false);
    return;
  }
  assert(trial.tick(7));  // The second heartbeat follows this zero.
  assert(stopped.linked && !stopped.sent && trial.driver.state() == State::ready);
  assert_locked();
  sample(300);
  assert(!stopped.samples && !request_wheel_review());
  if (test == "gate_short") {
    trial.expect_veto(8);
    return;
  }
  if (test == "short") {
    trial.expect_denial(8);
    return;
  }

  assert(trial.tick(8));  // First zero accepted after a heartbeat on the live link.
  assert(stopped.sent && !stopped.samples && !request_wheel_review());
  sample(340);
  assert(stopped.samples == 1 && !request_wheel_review());
  if (test == "gate_first_link") {
    // A connected bit followed by four reads does not imply four
    // independent samples after a qualifying motor zero.
    sample(360);
    sample(380);
    assert(stopped.samples == 3 && !request_wheel_review());
    sample(400);
    assert(stopped.samples == 4 && request_wheel_review());
    assert_locked();
    return;
  }
  assert(trial.tick(9));
  sample(380);
  assert(!request_wheel_review());
  if (test == "lost_sample") motor_driver.fault = "loop_one_reply";
  assert(trial.tick(10));
  const auto review = request_wheel_review();
  assert_locked();
  if (test == "lost_sample") {
    assert(!review);
    trial.expect_denial(11);
    return;
  }
  assert(review && !motor_driver.motion_attempts);
  if (test == "gate_no_local_event") {
    trial.expect_veto(11);
    return;
  }
  if (test == "no_local_event") {
    trial.expect_denial(11);
    return;
  }
  if (test == "no_independent_stop") {
    assert(!approve_wheels_locally(review, false));
    trial.expect_denial(11);
    return;
  }
  if (test == "expired_review") {
    assert(trial.tick(11));
    sample(460);
    assert(trial.tick(12));
    step(502);  // Exactly 100 ms after the review, still sending fresh zeros.
    assert(!approve_wheels_locally(review, true));
    trial.expect_denial(13);
    return;
  }

  // A single, separate simulated local event. Never derive it from host state.
  approval_signal = true;
  step(now);
  assert(wheels_armed && active_wheel_event == review);
  if (!trial.guarded) step(now, read_status);
  assert(!motor_driver.moving && !stopped.post_approval_zero);
  if (test == "missing_post_zero") {
    trial.expect_denial(11);
    return;
  }
  if (test == "gate_write_phase" || test == "gate_write_event") {
    const uint16_t address = test == "gate_write_phase" ?
      WheelStatus::phase_addr : WheelStatus::event_addr;
    wheel_status = {WheelStatus::ready, 42};
    uint8_t error = 0;
    dxl_slave_write_callback_func(address, error, nullptr);
    assert(error == DXL_ERR_ACCESS);
    assert_locked();
    trial.expect_veto(11);
    return;
  }
  if (test == "gate_skipped_approval" || test == "gate_without_zero") {
    if (test == "gate_skipped_approval") trial.injected = WheelStatus{WheelStatus::ready, 1};
    trial.expect_veto(11, test == "gate_without_zero");
    return;
  }
  if (trial.guarded) {
    assert(trial.tick(11) && stopped.post_approval_zero);
    assert(trial.observed.phase == WheelStatus::approved && trial.observed.event == review);
    if (test == "gate_stop_before_motion" || test == "gate_stuck_ready") {
      trial.stop(false, test == "gate_stuck_ready");
      return;
    }
    if (test == "gate_ready_timeout" || test == "gate_approval_timeout") {
      trial.injected = WheelStatus{test == "gate_ready_timeout" ?
        WheelStatus::ready : WheelStatus::approved, 1};
      assert(trial.tick(12) && trial.tick(13));
      trial.expect_veto(14, test == "gate_ready_timeout");
      return;
    }
    if (test == "gate_event_change") trial.injected = WheelStatus{WheelStatus::ready, 2};
    if (test == "gate_old_command") trial.old_stamp = clock().wall;
    if (test == "gate_premature_active") trial.injected = WheelStatus{WheelStatus::commanded, 1};
    if (test == "gate_expired") lock_wheels();
    if (test == "gate_event_change" || test == "gate_old_command" ||
        test == "gate_premature_active" || test == "gate_expired") {
      trial.expect_veto(12);
      return;
    }
    assert(trial.tick(12, true));
    assert(motor_driver.moving && motor_driver.motion_attempts == 1);
    assert(trial.observed.phase == WheelStatus::ready && trial.observed.event == review);
    if (test == "gate_stop_in_motion" || test == "gate_stuck_commanded") {
      trial.stop(true, test == "gate_stuck_commanded");
      return;
    }
    if (test == "gate_replayed_ready") {
      trial.injected = trial.observed;
      trial.expect_veto(13);
      return;
    }
    assert(test == "gate_motion_then_loss" && trial.tick(13, true));
    assert(trial.observed.phase == WheelStatus::commanded && trial.observed.event == review);
    step(619);
    assert(motor_driver.moving);
    step(620);
    assert_locked();
    assert(!motor_driver.moving && motor_driver.attempted_at == 620);
#ifdef MOVEIT_BUS_TRIAL
    assert(wheel_status.phase == WheelStatus::inhibited && !wheel_status.event);
    step(621);
    assert(!motor_driver.port_open && !wheel_torque_authorized);
    assert(bus_fault.result() == bus_stop::Result::zero_observed);
    // Even a successful stop snapshot does not reinstate a board grant.
    trial.expect_veto(16);
#else
    assert(wheel_status.phase == WheelStatus::stopping && !wheel_status.event);
    step(639);
    assert(BoardGrant::locked(wheel_status));
#endif
    return;
  }
  assert(test == "motion_then_loss");
  assert(trial.tick(11) && stopped.post_approval_zero && !motor_driver.moving);
  assert(trial.tick(12, true));
  assert(motor_driver.moving && motor_driver.motion_attempts == 1);
  // Complete host loss. The board loop keeps running without new packets.
  for (uint32_t time = 500; time < 580; time += 20) step(time);
  step(579);
  assert(motor_driver.moving);
  step(580);
  assert_locked();
  assert(!motor_driver.moving && motor_driver.attempted_at == 580);
  step(982);
  assert(!control_items.is_connect_ros2_node);
  step(983);
  step(984, [] { ++control_items.heart_beat; });
  step(985, zero);
  assert(control_items.is_connect_ros2_node);
  assert(!approve_wheels_locally(review, true));
  step(1000, reject_motion);
  assert_locked();
  assert(!motor_driver.moving);
}
#ifdef TIMER69
// Owner approval is injected only at tick 6. The Waffle owns all transitions
// from the physical stop window through the first motion and timeout.
void check_timer(const std::string &test) {
  now = UINT32_MAX - 59;  // Three 20 ms gaps wrap the mock clock to zero.
  motor_driver.torque=false;
  motor_driver.ticks[0]=motor_driver.ticks[1]=0;
  begin_wheel_torque(check_wheel_reset(true));
  assert(wheel_torque_authorized && now==0 && motor_driver.timer_writes==1);
  Trial trial;
  trial.guarded=true;
  trial.board.fault=test;
  for (unsigned seq=1; seq<=10; ++seq) {
    sample(seq*40-20);
    assert(trial.tick(seq));
    assert(!wheels_armed && !motor_driver.motion_attempts && !trial.board.echoes);
  }
  sample(420);
  assert(stopped.review && !wheels_armed);
  if (test=="missing_review") trial.injected=WheelStatus{WheelStatus::approved,1};
  if (test=="early_motion" || test=="missing_review" || test=="missing_echo" ||
      test=="altered_echo" || test=="echo_ack_loss") {
    assert(!trial.tick(11, test=="early_motion"));
    step(now+100);
    assert_locked();
    assert(!motor_driver.motion_attempts);
    return;
  }
  assert(trial.tick(11) && trial.board.echoes==1);
  assert(trial.observed.phase==WheelStatus::awaiting_echo && wheels_armed);
  if (test=="replayed_token") {
    assert(!trial.board.echo_if([]{return true;}, trial.observed.event));
    assert_locked();
    return;
  }
  sample(460);
  assert(trial.tick(12) && trial.observed.phase==WheelStatus::approved);
  assert(stopped.post_approval_zero && !motor_driver.motion_attempts);
  sample(500);
  assert(trial.tick(13,true) && trial.observed.phase==WheelStatus::ready);
  assert(motor_driver.moving && trial.board.echoes==1);
  if (test=="normal_stop") {
    trial.stop(true,false);
    assert(motor_driver.port_open && !motor_driver.moving && !unconfirmed_stop);
    return;
  }
  if (test=="lost_timer") motor_driver.ticks[1]=0;
  for (int i=1; i<=6; ++i) {
    if (test=="heartbeat_only") step(520+20*i, []{++control_items.heart_beat;});
    else sample(520+20*i);
  }
  assert_locked();
  assert(!motor_driver.port_open && !motor_driver.moving);
}
#endif
}  // namespace host69
