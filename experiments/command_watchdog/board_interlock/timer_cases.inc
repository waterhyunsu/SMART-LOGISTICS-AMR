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
  if (test == "wrap") now = UINT32_MAX - 144;
  if (test=="settle_wrap" || test=="guard_stop_wrap") now = UINT32_MAX - 230;
  motor_driver.torque = false;
  motor_driver.ticks[0] = motor_driver.ticks[1] = 0;
  if (test == "existing") motor_driver.ticks[0] = motor_driver.ticks[1] = 5;
  if (test == "wrong_model" || test == "ignore_timer") motor_driver.fault = test;
  if (test == "asymmetric") motor_driver.ticks[0] = 5;
  if (test == "tripped") motor_driver.ticks[0] = motor_driver.ticks[1] = 255;
  if (test == "button_at_boot") buttons = 1;
  if (test == "moving_boot") motor_driver.speed[0] = 2;
  if (test == "boot_timing" || test == "boot_timing_expired") motor_driver.fault=test;
  begin_wheel_torque(check_wheel_reset(true));
  if (test == "boot_timing_expired") {
    assert(!motor_driver.torque_ons && !wheel_torque_authorized);
    assert(!motor_driver.motion_attempts && !motor_driver.port_open);
    return;
  }
  if (test == "boot_timing") {
    assert(wheel_torque_authorized && motor_driver.torque_ons == 1);
    assert(!motor_driver.motion_attempts);
    return;
  }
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
#ifdef MOVEIT_PARKED_RECHECK
  if (test.find("parked_")==0 && test!="parked_right_speed" && test!="parked_ticks_only") {
    step(now+20);
    assert(wheel_status.phase==WheelStatus::locked && !wheel_status.event);
    motor_driver.speed[0]=2;
    motor_driver.after_feedback=test.substr(7);
    if (test=="parked_goal") motor_driver.goal[0]=1;
    step(now+20, read_status);
    assert(!wheels_armed && !motor_driver.motion_attempts && !wheel_status.event);
    if (test=="parked_transient" || test=="parked_twice") {
      assert(!bus_fault.latched() && motor_driver.port_open && wheel_torque_authorized);
      assert(wheel_status.phase==WheelStatus::locked && !control_items.present_velocity[0]);
      if (test=="parked_transient") return;
      motor_driver.speed[0]=2;
      motor_driver.after_feedback="transient";
      step(now+20, read_status);
    }
    assert(bus_fault.latched() && !motor_driver.port_open && !wheel_torque_authorized);
    assert(wheel_status.phase==WheelStatus::inhibited && !wheel_status.event);
    return;
  }
#endif
  if (test=="parked_right_speed" || test=="parked_ticks_only") {
    // A previous link has timed out. No host zero, approval or motion command.
    for (int i=0; i<5; ++i) step(now+20, heartbeat);
    for (int i=0; i<27; ++i) step(now+20, read_status);
    assert(!control_items.is_connect_ros2_node && control_items.heart_beat==5);
    assert(wheel_status.phase==WheelStatus::locked && !wheel_status.event);
    assert(!unconfirmed_stop && !bus_fault.latched() && !motor_driver.motion_attempts);
    assert(!motor_driver.goal[0] && !motor_driver.goal[1]);
    const auto right=control_items.present_position[1];
    const auto attempts=motor_driver.attempts, reads=motor_driver.reads;
    // The fixture mirrors encoder positions. Keep the same right delta in
    // both cases and vary only the reported right speed.
    motor_driver.position+=2;
    motor_driver.speed[1]=test=="parked_right_speed" ? -3 : 0;
    step(now+20, read_status);
    assert_locked();
    assert(!control_items.cmd_vel_linear[0] && !control_items.cmd_vel_angular[2]);
    assert(!control_items.present_velocity[0] && control_items.present_position[1]==right-2);
    assert(!motor_driver.motion_attempts && !wheel_status.event);
    if (test=="parked_ticks_only") {
      assert(!control_items.present_velocity[1] && wheel_status.phase==WheelStatus::locked);
      assert(!unconfirmed_stop && !bus_fault.latched() && motor_driver.port_open);
      return;
    }
    // observe_wheels rejects nonzero speed while inactive. The terminal fault
    // records 0xa006 even though no earlier motion was commanded.
    assert(control_items.present_velocity[1]==-3 && unconfirmed_stop && !zero_transmitted);
    assert(bus_fault.result()==bus_stop::Result::prior_stop_unconfirmed);
    assert(bus_fault.left()==bus_stop::Wheel::unknown && bus_fault.right()==bus_stop::Wheel::unknown);
    assert(wheel_status.phase==WheelStatus::inhibited && !motor_driver.port_open);
    assert(!motors_connected && !wheel_torque_authorized && !control_items.motor_torque_enable_state);
    motor_driver.speed[1]=0;
    for (int i=0; i<6; ++i) step(now+20, read_status);
    assert(control_items.heart_beat==5 && control_items.present_velocity[1]==-3);
    assert(motor_driver.reads==reads+1 && motor_driver.attempts==attempts);
    assert(wheel_status.phase==WheelStatus::inhibited && !wheel_status.event);
    return;
  }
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
  if (test=="pulse_both_moving") {
    // One 0.01 m/s host command. No refresh after the accompanying heartbeat.
    step(now+20, []{
      assert(write_axis(ADDR_CMD_VEL_LINEAR_X, 1));
      assert(write_axis(ADDR_CMD_VEL_ANGULAR_Z, 0));
    });
    step(now, heartbeat);
    const uint32_t pulse=now;
    assert(wheels_armed && motor_driver.moving);
    const auto sample=[&](uint32_t elapsed, int32_t left, int32_t right) {
      motor_driver.speed[0]=left;
      motor_driver.speed[1]=right;
      step(pulse+elapsed, read_status);
      assert(control_items.present_velocity[0]==left && control_items.present_velocity[1]==right);
    };
    sample(34,0,0);
    sample(54,1,1);
    sample(77,5,4);
    sample(97,9,7);  // Synthetic last bus update to match the observed cache.
    const auto reads=motor_driver.reads, writes=motor_driver.attempts;
    step(pulse+100);
    assert_locked();
    assert(!motor_driver.goal[0] && !motor_driver.goal[1] && bus_fault.zero_sent());
    // Residual magnitudes are unknown. Deliberately differ from the cache.
    motor_driver.speed[0]=motor_driver.speed[1]=1;
    step(pulse+101);
    assert(bus_fault.result()==bus_stop::Result::both_unconfirmed);
    assert(bus_fault.left()==bus_stop::Wheel::moving && bus_fault.right()==bus_stop::Wheel::moving);
    assert((0xa000u | unsigned(bus_fault.right())<<8 | unsigned(bus_fault.left())<<4 |
            unsigned(bus_fault.result()))==0xa449u);
    assert(!motor_driver.port_open && !motors_connected && !wheel_torque_authorized);
    motor_driver.speed[0]=motor_driver.speed[1]=0;
    for (unsigned elapsed : {150u, 550u, 700u}) {
      step(pulse+elapsed, read_status);
      assert(wheel_status.phase==WheelStatus::inhibited && !wheel_status.event);
      assert(control_items.cmd_vel_linear[0]==1 && control_items.cmd_vel_angular[2]==0);
      assert(control_items.present_velocity[0]==9 && control_items.present_velocity[1]==7);
      assert(motor_driver.reads==reads+1 && motor_driver.attempts==writes+1);
    }
    return;
  }
  step(now+20, motion);
  assert(motor_driver.moving && wheels_armed);
  step(now, heartbeat);  // Align both last valid times for the boundary case.
  const uint32_t last=now;
  if (test.find("guard_report_")==0) {
    const auto writes=motor_driver.attempts, reads=motor_driver.reads;
    motor_driver.ignore_zero=test=="guard_report_ignored";
    step(last+1, zero);
    assert_locked();
    if (test=="guard_report_both") motor_driver.speed[0]=motor_driver.speed[1]=1;
    if (test=="guard_report_right") motor_driver.speed[1]=-3;
    if (test=="guard_report_left") motor_driver.speed[0]=1;
    if (test=="guard_report_partial") motor_driver.fault="loop_one_reply";
    if (test=="guard_report_late") motor_driver.read_delay=80;
    step(last+20, read_status);
    assert_locked();
    assert(bus_fault.result()==bus_stop::Result::prior_stop_unconfirmed);
    const bool unknown=test=="guard_report_partial" || test=="guard_report_late";
    const auto expected=[&](int wheel) {
      using bus_stop::Wheel;
      if (unknown) return Wheel::unknown;
      if (motor_driver.goal[wheel]) return Wheel::residual_goal;
      return motor_driver.speed[wheel] ? Wheel::moving : Wheel::zero;
    };
    assert(bus_fault.left()==expected(0) && bus_fault.right()==expected(1));
    assert(!motor_driver.port_open && !motors_connected && !wheel_torque_authorized);
    step(now+20, heartbeat);
    step(now+1, zero);
    step(now+1, submit_echo);
    assert_locked();
    assert(!echo_ok && !wheel_status.event && unconfirmed_stop);
    assert(motor_driver.attempts==writes+1 && motor_driver.reads==reads+1);
    return;
  }
  if (test.find("guard_stop_")==0) {
    const auto writes=motor_driver.attempts;
    if (test=="guard_stop_boundary" || test=="guard_stop_wrap" ||
        test=="guard_stop_ignored") {
      // The zero write finishes when the periodic control slot is due.
      // A second write or a same-ms read could refresh an unconfirmed goal.
      if (test=="guard_stop_wrap") assert(last > UINT32_MAX - 20);
      motor_driver.send_delay=1;
      motor_driver.ignore_zero=test=="guard_stop_ignored";
      const auto reads=motor_driver.reads;
      step(last+19, zero);
      assert_locked();
      assert(unconfirmed_stop && zero_transmitted && now==last+20);
      assert(motor_driver.attempts==writes+1);
      step(last+20, read_status);
      assert(motor_driver.reads==reads && motor_driver.attempts==writes+1);
      assert(wheel_status.phase==WheelStatus::stopping && !wheel_status.event);
      step(last+21, read_status);
      assert_locked();
      if (!motor_driver.ignore_zero) {
        assert(!unconfirmed_stop && !bus_fault.latched() && motor_driver.port_open);
        assert(wheel_status.phase==WheelStatus::locked && !wheel_status.event);
        return;
      }
      assert(motor_driver.moving && motor_driver.reads==reads+1);
    } else {
      // The motor timer was sampled just before the ordinary host zero.
      // Its freshness cannot replace the last pre-stop heartbeat.
      const bool late_read=test=="guard_stop_read_crosses_expiry";
      step(last+(late_read ? 79 : 80), zero);
      assert_locked();
      assert(unconfirmed_stop && zero_transmitted);
      const auto reads=motor_driver.reads;
      if (test=="guard_stop_usb_loss") {
        port_dxl_slave.tx_ok=false;
        step(last+81, read_status);
      } else if (late_read) {
        motor_driver.read_delay=1;
        step(last+99);
      } else {
        if (test=="guard_stop_new_beat") step(last+81, heartbeat);
        step(last+100);
      }
      assert(motor_driver.reads==reads+(late_read ? 1 : 0));
    }
    assert(bus_fault.result()==bus_stop::Result::prior_stop_unconfirmed);
    assert(unconfirmed_stop && !wheel_torque_authorized && !motor_driver.port_open);
    const auto reads=motor_driver.reads;
    step(now+20, heartbeat);
    step(now+1, zero);
    step(now+1, submit_echo);
    assert_locked();
    assert(!echo_ok && !wheel_status.event && motor_driver.reads==reads);
    assert(motor_driver.attempts==writes+1);
    return;
  }
  if (test=="stop_feedback_expired" || test=="ignored_zero_feedback_expired") {
    // The ordinary zero was transmitted. A stalled loop misses its readback.
    // Reissuing even a zero or a read would refresh the motor bus watchdog.
    motor_driver.ignore_zero = test=="ignored_zero_feedback_expired";
    const auto attempts=motor_driver.attempts;
    step(last+1, zero);
    assert_locked();
    assert(unconfirmed_stop && zero_transmitted && motor_driver.attempts==attempts+1);
    const auto reads=motor_driver.reads;
    step(last+100);
    step(last+101);
    assert(motor_driver.attempts==attempts+1 && motor_driver.reads==reads);
    assert(bus_fault.result()==bus_stop::Result::prior_stop_unconfirmed);
    assert(!motor_driver.port_open && !wheel_torque_authorized && !motors_connected);
    step(last+120, heartbeat);
    step(last+121, zero);
    step(last+122, submit_echo);
    assert_locked();
    assert(!echo_ok && unconfirmed_stop && motor_driver.reads==reads &&
           motor_driver.attempts==attempts+1);
    return;
  }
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
