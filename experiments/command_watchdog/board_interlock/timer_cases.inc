// Pinned Waffle callbacks with a synthetic host, two XM430s and a fake clock.
static uint32_t echo_value;
static bool echo_ok;
static void submit_echo() {
  wheel_echo_word = echo_value;
  uint8_t error = 0;
  dxl_slave_write_callback_func(WheelStatus::echo_addr, error, nullptr);
  echo_ok = error == 0;
}
static void timer_run(const std::string &test) {
  if (test == "wrap") now = UINT32_MAX - 164;
  if (test=="settle_wrap") now = UINT32_MAX - 250;
  motor_driver.torque = false;
  motor_driver.ticks[0] = motor_driver.ticks[1] = 0;
  if (test == "existing") motor_driver.ticks[0] = motor_driver.ticks[1] = 5;
  if (test == "wrong_model" || test == "ignore_timer") motor_driver.fault = test;
  if (test == "asymmetric") motor_driver.ticks[0] = 5;
  if (test == "tripped") motor_driver.ticks[0] = motor_driver.ticks[1] = 255;
  if (test == "button_at_boot") buttons = 1;
  if (test == "moving_boot") motor_driver.speed[0] = 2;
  begin_wheel_torque(check_wheel_reset(true));
  if (test == "tripped" || test == "wrong_model" || test == "asymmetric" ||
      test == "button_at_boot" || test == "ignore_timer" || test == "moving_boot") {
    assert(!motor_driver.torque_ons && !wheel_torque_authorized);
    assert(motor_driver.timer_writes == (test == "ignore_timer" ? 1u : 0u));
    step(now + 20, reject_motion);
    assert(!motor_driver.motion_attempts && !motor_driver.port_open);
    return;
  }
  assert(motor_driver.timer_writes == (test == "existing" ? 0u : 1u));
  assert(wheel_torque_authorized && motor_driver.torque_ons == 1);
  assert(motor_driver.ticks[0] == 5 && motor_driver.ticks[1] == 5);
  const auto heartbeat = []{ ++control_items.heart_beat; };
  step(now+1, heartbeat);
  step(now+1);
  step(now+1, heartbeat);
  for (int i=0; i<6; ++i) {
    step(now+20, zero);
    if (i == 2) step(now+1, heartbeat);
  }
  assert_locked();
  assert(stopped.review && !motor_driver.motion_attempts);
  if (test=="no_echo") {
    step(now+1, reject_motion);
    assert_locked();
    return;
  }
  if (test=="partial") step(now+1, []{ read_item(116); });
  else if (test!="unread") step(now+1, read_status);
  assert(wheel_status.phase==WheelStatus::awaiting_echo && wheel_status.event);
  echo_value=wheel_status.event;
  if (test=="wrong_echo") ++echo_value;
  if (test=="stale") for (int i=0; i<5; ++i) step(now+20, zero);
  if (test=="tx_loss") port_dxl_slave.tx_ok=false;
  if (test!="no_review_zero") step(now+1, zero);
  if (test!="no_review_beat") step(now+1, heartbeat);
  if (test=="unframed") port_dxl_slave.framed=false;
  if (test=="button") buttons=2;
  if (test=="ack_loss") port_dxl_slave.tx_ok=false;
  step(now+1, submit_echo);
  if (test=="stale" || test=="partial" || test=="wrong_echo" || test=="unread" ||
      test=="unframed" || test=="tx_loss" || test=="no_review_zero" ||
      test=="no_review_beat" || test=="button" || test=="ack_loss") {
    assert(!echo_ok || test=="ack_loss");
    assert_locked();
    step(now+1, reject_motion);
    assert(!motor_driver.motion_attempts);
    return;
  }
  assert(echo_ok && wheels_armed && !motor_driver.motion_attempts);
  if (test=="replay") {
    step(now+1, submit_echo);
    assert(!echo_ok);
    assert_locked();
    return;
  }
  step(now+1, read_status);
  assert(wheel_status.phase==WheelStatus::approved && wheel_status.event==echo_value);
  if (test=="early_move") {
    step(now+1, reject_motion);
    assert_locked();
    return;
  }
  step(now+1, zero);
  step(now+1, read_status);
  assert(wheel_status.phase==WheelStatus::ready);
  step(now+20, motion);
  assert(motor_driver.moving && wheels_armed);
  step(now, heartbeat);  // Align both last valid times for the boundary case.
  const uint32_t last=now;
  if (test.find("settle_")==0) {
    // Simulate residual speed with both motor goals at zero on readback.
    const unsigned attempts=motor_driver.attempts;
    if (test=="settle_wrap") assert(last > UINT32_MAX - 20);
    step(last+1, zero);
    assert_locked();
    assert(!motor_driver.moving && unconfirmed_stop && zero_transmitted);
    const auto reads=motor_driver.reads;
    if (test!="settle_right") motor_driver.speed[0]=1;
    if (test=="settle_right" || test=="settle_both") motor_driver.speed[1]=-1;
    if (test=="settle_bad_goal") motor_driver.goal[1]=4;
    if (test=="settle_bad_read") motor_driver.fault="loop_one_reply";
    step(last+20);
    publish_wheel_status();
    const auto fault = [&](unsigned allowed_reads) {
      assert(bus_fault.latched() && !motor_driver.port_open && unconfirmed_stop);
      assert(!wheel_torque_authorized && !motors_connected);
      assert_locked();
      for (int i=1; i<=4; ++i) {
        step(now+20, heartbeat);
        step(now+1, zero);
        step(now+1, read_status);
      }
      assert(motor_driver.reads==reads+allowed_reads);
      assert(motor_driver.attempts==attempts+1 && !wheels_armed);
    };
    if (test=="settle_installed" || test=="settle_bad_goal" || test=="settle_bad_read") {
      assert(wheel_status.phase==WheelStatus::inhibited);
      return fault(1);
    }
    assert(wheel_status.phase==WheelStatus::stopping && !wheel_status.event);
    assert(!bus_fault.latched() && unconfirmed_stop && !request_wheel_review());
    assert(motor_driver.attempts==attempts+1 && motor_driver.reads==reads+1);
    if (test=="settle_early_motion") {
      step(last+21, reject_motion);
      return fault(1);
    }
    if (test=="settle_silence") {
      step(last+40);
      step(last+99);
      assert(unconfirmed_stop && !bus_fault.latched());
      step(last+100);
      return fault(1);
    }
    if (test=="settle_no_host") {
      step(last+21, read_status);  // Too early. Cannot be reused later.
      step(last+40, []{ read_item(112); });
      step(last+60, []{ read_item(116); });
      step(last+80, zero);
      assert(unconfirmed_stop && !bus_fault.latched());
      step(last+100, read_status);
      return fault(1);
    }
    if (test=="settle_tx_loss") port_dxl_slave.tx_ok=false;
    if (test=="settle_malformed") dxl_slave.deliver=false;
    if (test=="settle_button") buttons=1;
    if (test=="settle_repeat_beat") {
      step(last+30, heartbeat);
      return fault(1);
    }
    if (test=="settle_late") motor_driver.read_delay=60;
    if (test=="settle_timer_lost") motor_driver.ticks[0]=0;
    if (test=="settle_second_bad") motor_driver.fault="loop_one_reply";
    if (test=="settle_second_goal") motor_driver.goal[0]=1;
    if (test!="settle_persistent") motor_driver.speed[0]=motor_driver.speed[1]=0;
    step(last+40, read_status);
    if (test=="settle_tx_loss" || test=="settle_malformed" || test=="settle_button")
      return fault(1);
    if (test=="settle_timer_lost") {
      assert(bus_fault.latched() && !motor_driver.port_open && !wheel_torque_authorized);
      assert_locked();
      return;
    }
    if (test=="settle_late" || test=="settle_second_bad" || test=="settle_second_goal" ||
        test=="settle_persistent") return fault(2);
    publish_wheel_status();
    assert(wheel_status.phase==WheelStatus::locked && !wheel_status.event && !unconfirmed_stop);
    assert(!request_wheel_review() && motor_driver.port_open && !bus_fault.latched());
    step(last+61, reject_motion);
    assert_locked();
    return;
  }
  if (test=="timer_lost") motor_driver.ticks[1]=0;
  if (test=="pending_write" || test=="bad_reply_level") motor_driver.fault=test;
  if (test=="ignored_stop") motor_driver.ignore_zero=true;
  if (test=="bad_feedback") motor_driver.fault="loop_one_reply";
  if (test=="timer_lost" || test=="bad_feedback" || test=="pending_write" || test=="bad_reply_level") step(now+20);
  else {
    for (int i=1; i<=4; ++i) step(last+i*20, test=="heartbeat_only" ? +heartbeat : read_status);
    assert(wheels_armed && motor_driver.moving);
    if (test=="failed_stop") motor_driver.fail_once=true;
    step(last+100);
  }
  assert_locked();
  step(now+1);
  assert(!motor_driver.port_open && !wheel_torque_authorized && !motors_connected);
  assert(motor_driver.moving == (test=="ignored_stop" || test=="failed_stop"));
  const auto reads=motor_driver.reads, writes=motor_driver.attempts;
  for (int i=0; i<20; ++i) {
    step(now+20, heartbeat);
    step(now+1, zero);
    step(now+1, submit_echo);
    assert(!echo_ok);
    assert_locked();
  }
  assert(reads==motor_driver.reads && writes==motor_driver.attempts);
}
