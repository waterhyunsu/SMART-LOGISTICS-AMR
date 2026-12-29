// Run the patched Waffle loop with synthetic GPIO, USB and motor responses.
static void check_button_trial(const std::string &test) {
  if (test == "wrap") now = UINT32_MAX - 510;
  motor_driver.torque = false;
  stop_signal = test != "no_cut";
  buttons = test == "boot_held";
  begin_wheel_torque(true);
  if (!stop_signal || buttons) {
    assert(!wheel_torque_authorized && !motor_driver.torque_ons);
    return;
  }
  assert(wheel_torque_authorized);
  const auto maintain = [] { ++control_items.heart_beat; zero(); };
  step(now + 1, [] { ++control_items.heart_beat; });
  step(now + 1);
  step(now + 1, [] { ++control_items.heart_beat; });
  if (test == "held_early") buttons = 1;
  for (int i = 0; i < 20; ++i) step(now + 10, maintain);
  if (test != "held_early") assert(stopped.review);
  assert_locked();
  buttons = test == "both" ? 3 : test == "sw2_idle" ? 2 : 1;
  for (int i = 0; i < (test == "too_short" ? 6 : test == "too_long" ? 180 : 35); ++i) {
    if (test == "short_observed" && i == 19) { now += 20; break; }
    if (test == "mid_packet" && i == 15) {
      buttons = 0;
      publish_wheel_status();
      buttons = 1;
    }
    if (i == 12) {
      if (test == "gap") now += 60;
      if (test == "tx_fault") port_dxl_slave.tx_ok = false;
      if (test == "lost_stop") stop_signal = false;
      if (test == "missed_feedback") motor_driver.fault = "loop_one_reply";
      if (test == "cancel") step(now + 1, reject_motion);
    }
    step(now + 10, maintain);
    assert_locked();
    if (i > 2 && test == "release") {
      assert(wheel_status.phase == WheelStatus::reviewing && !wheel_status.event);
      assert(control_items.push_button[0] && !control_items.push_button[1]);
    }
  }
  buttons = 0;
  for (int i = 0; i < 50 && !wheels_armed; ++i) {
    if (test == "mid_release" && i == 8) {
      buttons = 1;
      enforce_wheel_guard(now);
      buttons = 0;
    }
    if (i == 8 && test == "bounce") buttons = 1;
    if (i == 8 && test == "sw2_release") buttons = 2;
    if (i == 9) buttons = 0;
    step(now + 10, maintain);
    if (i < 24) assert_locked();
  }
  assert(!motor_driver.motion_attempts);
  if (test != "release" && test != "sw1_motion" && test != "sw2_motion" &&
      test != "no_zero" && test != "wrap" && test != "expiry") {
    assert_locked();
    step(now + 1, reject_motion);
    assert(!motor_driver.motion_attempts);
    return;
  }
  assert(wheels_armed && !buttons && active_wheel_event);
  step(now + 1, read_status);
  assert(wheel_status.phase == WheelStatus::approved && !control_items.push_button[0]);
  if (test == "no_zero" || test == "expiry") {
    if (test == "expiry") step(now + 100);
    step(now + 1, reject_motion);
    assert_locked();
    assert(!motor_driver.motion_attempts);
    return;
  }
  step(now + 1, zero);
  step(now + 1, read_status);
  assert(wheel_status.phase == WheelStatus::ready);
  step(now + 20, motion);
  assert(motor_driver.moving && wheels_armed);
  buttons = test == "sw1_motion" ? 1 : 2;
  step(now + 1);
  assert_locked();
  assert(!motor_driver.moving);
  buttons = 0;
  for (int i = 0; i < 20; ++i) step(now + 10, maintain);
  assert(!wheel_torque_authorized && !motor_driver.port_open);
  step(now + 1, reject_motion);
  assert_locked();
}
