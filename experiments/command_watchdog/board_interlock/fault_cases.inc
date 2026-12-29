// Patched Waffle loop, host and motor I/O replaced by deterministic doubles.
static void check_fault_trial(const std::string &test) {
  motor_driver.torque = false;
  if (test == "disabled_left") motor_driver.ticks[0] = 0;
  if (test == "disabled_right") motor_driver.ticks[1] = 0;
  if (test == "unexpected_lease") motor_driver.ticks[0] = motor_driver.ticks[1] = 6;
  if (test == "wrong_model" || test == "failed_at_boot") motor_driver.fault = test;
  if (test == "stuck_torque") motor_driver.torque = true;
  if (test == "no_cut") stop_signal = false;
  if (test == "reset_failure") {
    const bool reset_ok = check_wheel_reset(false);
    assert(!reset_ok);
    const auto writes = motor_driver.attempts;
    begin_wheel_torque(reset_ok);
    step(now + 20);
    assert(!wheel_torque_authorized && !motor_driver.port_open && writes == motor_driver.attempts);
    return;
  }
  begin_wheel_torque(true);
  if (test.find("disabled") == 0 || test == "unexpected_lease" ||
      test == "wrong_model" || test == "failed_at_boot" ||
      test == "stuck_torque" || test == "no_cut") {
    assert(!wheel_torque_authorized && !motor_driver.torque_ons);
    const auto writes = motor_driver.attempts, reads = motor_driver.reads;
    for (int i = 0; i < 5; ++i) step(now + 20, zero);
    assert(!motor_driver.port_open && writes == motor_driver.attempts && reads == motor_driver.reads);
    return;
  }
  assert(wheel_torque_authorized);
  const uint32_t start_at = now;
  if (test == "idle_read" || test == "idle_watchdog") {
    if (test == "idle_read") motor_driver.fault = "loop_failed_read";
    else motor_driver.ticks[1] = 0;
    step(now + 20);
    step(now + 1);
    assert(!wheel_torque_authorized && !motor_driver.port_open);
    return;
  }
  step(start_at + 1, [] { ++control_items.heart_beat; });
  step(start_at + 2);
  step(start_at + 3, [] { ++control_items.heart_beat; });
  for (uint32_t i = 20; i <= 120; i += 20) step(start_at + i, zero);
  assert(stopped.review && !wheels_armed);
  approval_signal = true;
  step(start_at + 121);
  step(start_at + 122, read_status);
  assert(wheel_status.phase == WheelStatus::approved);
  step(start_at + 124, zero);
  step(start_at + 125, read_status);
  assert(wheel_status.phase == WheelStatus::ready);
  step(start_at + 140, motion);
  assert(motor_driver.moving && wheels_armed);
  if (test == "approval") return;
  const auto previous = motor_driver.attempts;
  if (test == "dropped_zero") motor_driver.fail_once = true;
  if (test == "ignored_zero") motor_driver.ignore_zero = true;
  if (test == "late_zero") motor_driver.send_delay = 20;
  if (test == "lost_monitor") stop_signal = false;
  if (test == "no_motor_link") motors_connected = false;
  if (test == "left_only") motor_driver.fault = "loop_one_reply";
  if (test == "lost_feedback") motor_driver.fault = "loop_failed_read";
  if (test == "trip_after_motion") motor_driver.ticks[1] = 255;
  if (test == "read_expiry") {
    motor_driver.fault = "read_expiry";
    const auto before = motor_driver.reads;
    step(start_at + 239);
    assert(motor_driver.reads == before + 2);  // telemetry + model only
  } else if (test == "normal" || test == "stop_drift" || test == "missed_stop") {
    if (test == "missed_stop") motor_driver.fail_once = true;
    step(start_at + 142, zero);
    if (test == "stop_drift") motor_driver.speed[1] = 3;
    step(start_at + 160);
    if (test == "normal") {
      assert_locked();
      assert(motor_driver.port_open && !unconfirmed_stop && !motor_driver.moving);
      return;
    }
  } else if (test == "lost_feedback" || test == "trip_after_motion") step(start_at + 160);
  else if (test == "last_check") {
    delay_on_led = 1;
    step(start_at + 239);
  } else step(start_at + 240);
  assert_locked();
  step(now + 1);
  assert(!wheel_torque_authorized && !motor_driver.port_open && !motors_connected);
  assert(motor_driver.attempts <= previous + 1);
  if (test == "ignored_zero" || test == "dropped_zero" || test == "missed_stop")
    assert(motor_driver.moving);  // Never report an unobserved stop as measured.
  if (test == "silent") assert(!motor_driver.moving && motor_driver.attempts == previous + 1);
  if (test == "left_only") {
    assert(bus_fault.left() == bus_stop::Wheel::zero);
    assert(bus_fault.right() == bus_stop::Wheel::missing);
  }
  if (test == "reopen") motor_driver.port_open = true;
  if (test == "reconnect") {
    step(now + 520);
    assert(!control_items.is_connect_ros2_node);
    step(now + 1, [] { ++control_items.heart_beat; });
    step(now + 1, zero);
    assert(control_items.is_connect_ros2_node);
    step(now + 1, reject_motion);
    assert_locked();
  }
  const auto reads = motor_driver.reads, writes = motor_driver.attempts;
  for (int i = 0; i < 24; ++i) {
    stop_signal = true;
    approval_signal = i % 2;
    step(now + 20, [] { ++control_items.heart_beat; });
    step(now + 1, zero);
    assert_locked();
    assert(!motor_driver.port_open && wheel_status.phase == WheelStatus::inhibited);
  }
  assert(motor_driver.reads == reads && motor_driver.attempts == writes);
}
