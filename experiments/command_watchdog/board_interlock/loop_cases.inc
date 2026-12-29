// Never call a guard hook here. Use only the inputs seen by the patched loop.
void check_loop(const std::string &test) {
  if (test == "loop_no_stop") stop_signal = false;
  if (test == "loop_held") approval_signal = true;
  step(1, [] { ++control_items.heart_beat; });
  step(2);
  step(3, [] { ++control_items.heart_beat; });
  step(20, zero);
  assert(!motor_driver.moving && !motor_driver.motion_attempts);
  for (uint32_t t = 40; t <= 80; t += 20) {
    step(t, zero);
    assert_locked();
  }
  if (test == "loop_before_approval") {
    approval_signal = true;
    step(81);
    approval_signal = false;
  }
  if (test == "loop_left_goal") motor_driver.goal[0] = -5;
  if (test == "loop_right_goal") motor_driver.goal[1] = 5;
  if (test == "loop_left_velocity") motor_driver.speed[0] = 1;
  if (test == "loop_right_velocity") motor_driver.speed[1] = -1;
  if (test == "loop_creep") motor_driver.position = 3;
  if (test == "loop_feedback") {
    motor_driver.position = -218934;
    motor_driver.velocity = 403;
    motor_driver.current = -2;
  }
  if (test == "loop_one_reply" || test == "loop_wrong_id" || test == "loop_short" ||
      test == "loop_long" || test == "loop_left_error" || test == "loop_right_alert" ||
      test == "loop_failed_read" || test == "loop_torque_lost") motor_driver.fault = test;
  if (test == "loop_stale") motor_driver.read_delay = 100;
  step(100, zero);
  assert_locked();
  if (test == "loop_feedback") {
    assert(control_items.present_position[0] == -218934);
    assert(control_items.present_position[1] == 218934);
    assert(control_items.present_velocity[0] == 403);
    assert(control_items.present_velocity[1] == -403);
    assert(control_items.present_current[0] == -2);
    assert(control_items.present_current[1] == 2);
    return;
  }
  if (test == "loop_unwired" || test == "loop_no_stop" || !motor_driver.fault.empty() ||
      test == "loop_stale" || test == "loop_left_goal" || test == "loop_right_goal" ||
      test == "loop_left_velocity" || test == "loop_right_velocity" || test == "loop_creep") {
    if (test == "loop_unwired" || test == "loop_no_stop") {
      assert(wheel_status.phase == 0x4d570204 && wheel_status.event == 0);
    }
    assert(!stopped.review && !stopped.samples);
    approval_signal = true;
    step(now + 1, zero);
    step(now + 1, reject_motion);
    assert_locked();
    assert(!motor_driver.motion_attempts);
    return;
  }
  const auto review = stopped.review;
  assert(review && stopped.samples == 4 && !motor_driver.motion_attempts);
  if (test == "loop_expired_edge") {
    for (uint32_t t = 120; t < 200; t += 20) step(t, zero);
    approval_signal = true;
    step(200, zero);
    assert(stopped.review && stopped.review != review);
    step(201, reject_motion);
    assert_locked();
    return;
  }
  if (test == "loop_before_approval" || test == "loop_held" || test == "loop_zero_only") {
    step(101, zero);
    step(102, reject_motion);
    assert_locked();
    return;
  }
  approval_signal = true;
  step(101, test == "loop_same_loop_zero" ? zero : nullptr);
  if (test.find("loop_read_") == 0) {
    if (test == "loop_read_failed") {
      dxl_slave.deliver = false;
      step(102, read_status);
      assert_locked();
      return;
    }
    if (test == "loop_read_phase_only" || test == "loop_read_split")
      step(102, [] { read_item(112); });
    if (test == "loop_read_event_only" || test == "loop_read_split")
      step(103, [] { read_item(116); });
    step(104, zero);  // SDK already read locked before approval.
    step(105, read_status);
    assert(wheel_status.phase == WheelStatus::approved && wheel_status.event == review);
    step(106, zero);
    step(107, read_status);
    assert(wheel_status.phase == WheelStatus::ready && wheel_status.event == review);
    step(120, motion);
    assert(motor_driver.moving);
    return;
  }
  step(102, read_status);
  assert(wheel_status.phase == WheelStatus::approved && wheel_status.event == review);
  if (test == "loop_missing_zero" || test == "loop_same_loop_zero") {
    step(103, reject_motion);
    assert_locked();
    return;
  }
  step(104, zero);
  step(105);
  assert(wheel_status.phase == WheelStatus::ready && wheel_status.event == review);
  assert(!motor_driver.moving);
  if (test.find("loop_driver_") == 0) {
    if (test == "loop_driver_failed_write") {
      motor_driver.fail_once = true;
      int32_t prior[] = {4, -7};
      assert(!motor_driver.control_motors(.287f, .02f, .03f, prior));
      assert(prior[0] == 4 && prior[1] == -7);
      return;
    }
    if (test == "loop_driver_limited") {
      step(120, [] {
        assert(write_axis(ADDR_CMD_VEL_LINEAR_X, 26));
        assert(write_axis(ADDR_CMD_VEL_ANGULAR_Z, -182));
      });
      assert(motor_driver.goal[0] == 337 && motor_driver.goal[1] == -1);
    } else if (test == "loop_driver_left_zero") {
      step(120, [] {
        assert(write_axis(ADDR_CMD_VEL_LINEAR_X, 1));
        assert(write_axis(ADDR_CMD_VEL_ANGULAR_Z, 7));
      });
      assert(motor_driver.goal[0] == 0 && motor_driver.goal[1] == 25);
    } else {
      assert(test == "loop_driver_right_zero");
      step(120, [] {
        assert(write_axis(ADDR_CMD_VEL_LINEAR_X, 1));
        assert(write_axis(ADDR_CMD_VEL_ANGULAR_Z, -7));
      });
      assert(motor_driver.goal[0] == 25 && motor_driver.goal[1] == 0);
    }
    step(140);
    assert(wheels_armed && motor_driver.moving);
    return;
  }
  step(120, motion);
  step(121);
  assert(wheel_status.phase == WheelStatus::commanded && wheel_status.event == review);
  assert(motor_driver.moving);
  if (test == "loop_reappearing_goal" || test == "loop_reappearing_velocity" ||
      test == "loop_late_missing_pair") {
    step(122, zero);
    step(140);
    assert(wheel_status.phase == WheelStatus::locked);
    // No more host packets. Even after one successful stop, a later bad
    // report must revoke the proof. Simulate loss of the new zero write.
    if (test == "loop_reappearing_goal") motor_driver.goal[1] = -27;
    if (test == "loop_reappearing_velocity") motor_driver.speed[0] = 1;
    if (test == "loop_late_missing_pair") motor_driver.fault = "loop_one_reply";
    motor_driver.fail_once = true;
    step(160);
    assert(wheel_status.phase == WheelStatus::stopping && !wheel_status.event);
    motor_driver.goal[1] = motor_driver.speed[0] = 0;
    motor_driver.fault.clear();
    step(180);
    assert(wheel_status.phase == WheelStatus::stopping);
    step(200);
    assert(wheel_status.phase == WheelStatus::locked);
  } else if (test == "loop_button_raw") {
    buttons = 1;
    step(122);
    assert(motor_driver.attempted_at == 122);
  } else if (test == "loop_write_24bytes") {
    step(140, [] {
      assert(write_axis(150, 3));
      for (uint16_t addr = 154; addr <= 166; addr += 4) {
        uint8_t error = 0;
        dxl_slave_write_callback_func(addr, error, nullptr);
        assert(!error);
      }
      assert(write_axis(170, 0));
    });
    assert(wheels_armed && motor_driver.moving);
    return;
  } else if (test.find("loop_write_") == 0 || test == "loop_torque_off") {
    static uint16_t target;
    target = test == "loop_write_profile" ? 174 : test == "loop_write_debug" ? 14 :
             test == "loop_write_recalibrate" ? 59 : test == "loop_write_led" ? 20 :
             test == "loop_write_inactive" ? 154 : 149;
    control_items.motor_torque_enable_state = test != "loop_torque_off";
    if (target == 154) control_items.cmd_vel_linear[1] = 1;
    step(122, [] {
      uint8_t error = 0;
      dxl_slave_write_callback_func(target, error, nullptr);
      if (target == 149 && !control_items.motor_torque_enable_state) assert(!error);
      else assert(error == DXL_ERR_ACCESS);
    });
    assert(!motor_driver.torque_ons);
    if (test == "loop_torque_off") assert(!motor_driver.torque);
  } else if (test.find("loop_torque_") == 0) {
    motor_driver.fault = test;
    step(140);
    assert(motor_driver.attempted_at == 140 && !motor_driver.legacy_torque_reads);
  } else if (test == "loop_unconfirmed_goal" || test == "loop_stop_velocity" ||
             test == "loop_stop_invalid_pair" || test == "loop_failed_zero" ||
             test == "loop_same_ms_feedback" || test == "loop_stop_failed_send") {
    motor_driver.ignore_zero = test == "loop_unconfirmed_goal";
    motor_driver.fail_once = test == "loop_failed_zero" || test == "loop_stop_failed_send";
    if (test == "loop_stop_failed_send") step(140, motion);
    else if (test == "loop_same_ms_feedback") { buttons = 1; step(140); buttons = 0; }
    else step(122, zero);
    step(now + 1);
    assert(wheel_status.phase == 0x4d570205 && !wheel_status.event);
    if (test == "loop_stop_velocity") motor_driver.speed[1] = 1;
    if (test == "loop_stop_invalid_pair") motor_driver.fault = "loop_short";
    if (now < 140) {
      step(140);
      assert(wheel_status.phase == 0x4d570205 && !wheel_status.event);
    }
    motor_driver.ignore_zero = false;
    motor_driver.speed[1] = 0;
    motor_driver.fault.clear();
    step(160);
    if (test == "loop_unconfirmed_goal") {
      assert(wheel_status.phase == 0x4d570205);
      step(180);
    }
    assert(wheel_status.phase == WheelStatus::locked && !wheel_status.event);
  } else if (test == "loop_bad_left_echo" || test == "loop_bad_right_echo" ||
      test == "loop_delayed_echo") {
    if (test == "loop_bad_left_echo") ++motor_driver.goal[0];
    if (test == "loop_bad_right_echo") --motor_driver.goal[1];
    if (test == "loop_delayed_echo") {
      motor_driver.goal[1] = 0;
      motor_driver.read_delay = 7;
    }
    const auto previous = motor_driver.torque_reads;
    step(140, [] { assert_locked(); });  // Veto before processing more commands.
    assert(!motor_driver.moving && motor_driver.attempted_at == now);
    assert(motor_driver.torque_reads == previous);
  } else if (test == "loop_pending_command") {
    step(125, [] {
      assert(write_axis(ADDR_CMD_VEL_LINEAR_X, 0));
      assert(write_axis(ADDR_CMD_VEL_ANGULAR_Z, -5));
    });
    step(140);  // Must compare the preceding send, then transmit this new pair.
    step(160);
    assert(wheels_armed && motor_driver.moving);
    return;
  } else if (test == "loop_held_across_stop") {
    step(122, zero);
    step(123, [] { ++control_items.heart_beat; });
    for (uint32_t t = 140; t <= 240; t += 20) {
      step(t, zero);
      assert_locked();
    }
    assert(stopped.review && stopped.review != review);
    step(241, reject_motion);
  } else if (test == "loop_readiness_lost" || test == "loop_fresh_after_failure") {
    stop_signal = false;
    step(122);
    assert(!motor_driver.moving && motor_driver.attempted_at == 122);
    assert(wheel_status.phase == 0x4d570204 && !wheel_status.event);
    stop_signal = true;
    step(123, reject_motion);
    if (test == "loop_fresh_after_failure") {
      step(124, [] { ++control_items.heart_beat; });
      for (uint32_t t = 140; t <= 220; t += 20) step(t, zero);
      assert(stopped.review && stopped.review != review);
      approval_signal = false;
      step(221);
      approval_signal = true;
      step(222);
      step(223, read_status);
      step(224, zero);
      step(240, motion);
      assert(motor_driver.moving && active_wheel_event != review);
      return;
    }
  } else if (test == "loop_lost_during_read" || test == "loop_lost_during_send" ||
             test == "loop_missed_reply" || test == "loop_timeout_during_read") {
    motor_driver.lose_stop_on_read = test == "loop_lost_during_read";
    motor_driver.lose_stop_on_send = test == "loop_lost_during_send";
    if (test == "loop_missed_reply") motor_driver.fault = "loop_one_reply";
    if (test == "loop_timeout_during_read") motor_driver.read_delay = 80;
    step(140);
    assert(motor_driver.attempted_at == now && !motor_driver.tried_motion);
  } else if (test == "loop_failed_packet" || test == "loop_usb_backpressure") {
    if (test == "loop_usb_backpressure") port_dxl_slave.tx_ok = false;
    else dxl_slave.deliver = false;
    step(122, motion);
    assert(motor_driver.attempted_at == 122);
  } else if (test == "loop_no_status_refresh" || test == "loop_no_output_refresh") {
    // Read starts before the packet handler. Output happens after it.
    if (test == "loop_no_status_refresh") {
      step(160, [] { now += 59; motion(); });
      step(260, reject_motion);  // Last read 160, command and output 219.
      assert(motor_driver.attempted_at == 260);
    } else {
      motor_driver.read_delay = 4;
      step(140, motion);  // Output at 144.
      step(160, motion);  // Read but no output at 160.
      step(244, reject_motion);
      assert(motor_driver.attempted_at == 244);
    }
  } else {
    assert(test == "loop_approval");
    step(219);
    assert(wheels_armed && motor_driver.moving);
    step(220, reject_motion);
    assert(motor_driver.attempted_at == 220);
  }
  assert_locked();
  assert(!motor_driver.moving);
}

#ifdef PINNED_MOTOR
void check_boot(const std::string &test) {
  motor_driver.goal[1] = 42;  // Battery may have stayed on across a board reset.
  motor_driver.fault = test;
  if (test == "boot_no_monitor") stop_signal = false;
  if (test == "boot_button") buttons = 2;
  if (test == "boot_stale_goal") motor_driver.ignore_zero = true;
  if (test == "boot_moving") motor_driver.velocity = 1;
  boot_motor_path();
  if (test == "boot_torque_stuck" || test == "boot_stale_goal" ||
      test == "boot_missing_torque" || test == "boot_incomplete" ||
      test == "boot_failure_zero" || test == "boot_moving")
    assert(now < 5000);  // Never enter the long calibration after a bad reset.
  assert_locked();
  assert(!motor_driver.motion_attempts && !motor_driver.legacy_torque_reads);
  if (test == "boot_startup") {
    assert(motor_driver.enabled_at > 5000 && motor_driver.torque_ons == 1);
    assert(motor_driver.torque && motor_driver.position_reads >= 4 && motor_driver.torque_reads >= 2);
    assert(!motor_driver.goal[0] && !motor_driver.goal[1]);
  } else if (test == "boot_blocked_reenable") {
    control_items.motor_torque_enable_state = false;
    uint8_t error = 0;
    dxl_slave_write_callback_func(149, error, nullptr);
    assert(!error && !motor_driver.torque);
    control_items.motor_torque_enable_state = true;
    dxl_slave_write_callback_func(149, error, nullptr);
    assert(error == DXL_ERR_ACCESS && motor_driver.torque_ons == 1 && !motor_driver.torque);
  } else {
    if (test != "boot_failure_enable" && test != "boot_monitor_drop")
      assert(!motor_driver.torque_ons);
    if (test != "boot_torque_stuck") assert(!motor_driver.torque);
    stop_signal = true;
    buttons = 0;
    step(now + 20, zero);
    assert(!motor_driver.torque || test == "boot_torque_stuck");
  }
}
#endif
