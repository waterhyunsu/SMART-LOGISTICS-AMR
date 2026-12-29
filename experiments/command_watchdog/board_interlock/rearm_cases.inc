// Synthetic observations from an independent, local adapter. The DXL write
// callbacks and the actual candidate run() path supply axis and output evidence.
void sample(uint32_t time, int32_t left_ticks = 0, int32_t right_ticks = 0) {
  step(time);
  observe_wheels(time, {true, 0, 0, left_ticks}, {true, 0, 0, right_ticks});
}

uint64_t stopped_review(uint32_t start) {
  ++control_items.heart_beat;
  step(start, zero);
  assert(motor_driver.attempted_at == start && !motor_driver.tried_motion);
  assert_locked();
  assert(!request_wheel_review());
  for (unsigned i = 1; i <= 4; ++i) {
    sample(start + 20 * i, i % 3, -int32_t(i % 3));
    if (i < 4) assert(!request_wheel_review());
  }
  const auto review = request_wheel_review();
  assert(review && !motor_driver.moving);
  assert_locked();
  return review;
}

void check_status_reads(const std::string & test) {
  const auto interval = INTERVAL_MS_TO_UPDATE_CONTROL_ITEM;
  if (test == "rearm_read_success_alone") {
    ++control_items.heart_beat;
    for (uint32_t time = interval; time <= 5 * interval; time += interval)
      step(time, zero);
    assert(motor_driver.position_reads == 5 && motor_driver.velocity_reads == 5);
    assert(!request_wheel_review());  // No independent per-wheel goal proof.
    assert_locked();
    return;
  }

  const bool review_pending = test.find("read_review") != std::string::npos;
  const bool driving = test.find("read_motion") != std::string::npos;
  const auto review = stopped_review(20);
  if (!review_pending) assert(approve_wheels_locally(review, true));
  step(101, zero);
  if (driving) {
    motor_driver.position = 17;
    motor_driver.velocity = 3;
    step(119, motion);
    step(120);
    assert(motor_driver.moving);
  }
  const uint32_t last = driving ? 120 : 100;
  const auto reads = last / interval;
  motor_driver.position_ok = test.find("position") == std::string::npos &&
                             test.find("both") == std::string::npos;
  motor_driver.velocity_ok = test.find("velocity") == std::string::npos &&
                             test.find("both") == std::string::npos;
  assert(!motor_driver.position_ok || !motor_driver.velocity_ok);
  // Failures must invalidate even cached stationary zeros. When moving, leave
  // stale nonzero values in the failed channel and refresh the healthy one.
  motor_driver.position = motor_driver.velocity = 0;
  step(last + interval - 1);
  assert(motor_driver.position_reads == reads && motor_driver.velocity_reads == reads);
  assert(wheels_armed == !review_pending);
  if (review_pending) assert(request_wheel_review() == review);

  step(last + interval);
  assert(motors_connected);
  assert(motor_driver.position_reads == reads + 1 && motor_driver.velocity_reads == reads + 1);
  assert(control_items.present_position[0] == (driving && !motor_driver.position_ok ? 17 : 0));
  assert(control_items.present_velocity[1] == (driving && !motor_driver.velocity_ok ? -3 : 0));
  assert_locked();
  assert(!approve_wheels_locally(review, true));
  assert(motor_driver.attempted_at == last + interval && !motor_driver.tried_motion);
  motor_driver.position_ok = motor_driver.velocity_ok = true;
  step(last + 2 * interval, reject_motion);
  assert_locked();
  assert(!motor_driver.moving);
}

void check_rearm(const std::string & test) {
  if (test.find("rearm_read_") == 0) {
    check_status_reads(test);
    return;
  }
  assert(!request_wheel_review());
  assert(!approve_wheels_locally(0, true));
  if (test == "rearm_stale_start" || test == "rearm_overlap") {
    ++control_items.heart_beat;
    step(20, zero);
    sample(40);
    sample(60);
    sample(79);
    step(80, zero);
    now = 178;
    const WheelReading wheel{true, 0, 0, 0};
    observe_wheels(81, wheel, wheel);  // Acquisition took 97 ms.
    const auto review = request_wheel_review();
    assert(review);
    step(179, zero);
    if (test == "rearm_overlap") {
      observe_wheels(177, wheel, wheel);  // Started before the last completion.
      assert(!approve_wheels_locally(review, true));
    } else {
      now = 180;
      assert(request_wheel_review() == review);  // Read age 99 ms.
      step(220, zero);
      step(256, zero);
      now = 274;
      assert(!approve_wheels_locally(review, true));
      step(275, zero);
      step(276, reject_motion);
    }
    assert_locked();
    return;
  }
  const auto first = stopped_review(20);
  assert(approve_wheels_locally(first, true));
  assert(!approve_wheels_locally(first, true));
  if (test == "rearm_missing_zero" || test == "rearm_same_tick_zero" ||
      test == "rearm_half_zero" || test == "rearm_split_zero") {
    if (test == "rearm_same_tick_zero") step(100, zero);
    if (test == "rearm_half_zero" || test == "rearm_split_zero")
      step(101, [] { assert(write_axis(ADDR_CMD_VEL_LINEAR_X, 0)); });
    if (test == "rearm_split_zero")
      step(102, [] { assert(write_axis(ADDR_CMD_VEL_ANGULAR_Z, 0)); });
    step(119, reject_motion);
    step(120);
    assert(!motor_driver.moving);
    assert_locked();
    return;
  }
  step(101, zero);
  if (test == "rearm_first_linear" || test == "rearm_first_angular" ||
      test == "rearm_duplicate_axis") {
    if (test == "rearm_first_linear")
      step(120, [] { assert(write_axis(ADDR_CMD_VEL_LINEAR_X, 2)); });
    else if (test == "rearm_first_angular")
      step(120, [] { assert(write_axis(ADDR_CMD_VEL_ANGULAR_Z, 3)); });
    else
      step(120, [] {
        assert(write_axis(ADDR_CMD_VEL_LINEAR_X, 2));
        assert(!write_axis(ADDR_CMD_VEL_LINEAR_X, 3));
      });
    assert_locked();
    assert(motor_driver.attempted_at == 120 && !motor_driver.tried_motion);
    return;
  }
  if (test == "rearm_pair_expiry" || test == "rearm_finish_expiry" ||
      test == "rearm_pair_fresh") {
    step(180, zero);
    observe_wheels(180, {true, 0, 0, 0}, {true, 0, 0, 0});
    if (test == "rearm_pair_expiry")
      step(199, [] {
        assert(write_axis(ADDR_CMD_VEL_LINEAR_X, 2));
        ++now;
        assert(!write_axis(ADDR_CMD_VEL_ANGULAR_Z, 3));
      });
    else if (test == "rearm_finish_expiry")
      step(199, [] { motion(); ++now; });
    else {
      step(198, [] {
        assert(write_axis(ADDR_CMD_VEL_LINEAR_X, 2));
        ++now;
        assert(write_axis(ADDR_CMD_VEL_ANGULAR_Z, 3));
      });
      step(200);
      assert(wheels_armed && motor_driver.moving);
      return;
    }
    assert_locked();
    assert(motor_driver.attempted_at == 200 && !motor_driver.tried_motion);
    return;
  }
  step(119, motion);
  step(120);
  assert(motor_driver.moving);
  if (test == "rearm_normal_stop" || test == "rearm_after_normal_stop") {
    step(140, zero);
    assert_locked();
    assert(!motor_driver.moving);
    if (test == "rearm_normal_stop") {
      for (uint32_t t = 160; t <= 220; t += 20) {
        step(t, zero);
        observe_wheels(t, {true, 0, 0, 0}, {true, 0, 0, 0});
      }
      step(240, reject_motion);
      assert_locked();
      assert(!motor_driver.moving);
    } else {
      const auto second = stopped_review(160);
      assert(second != first && !approve_wheels_locally(first, true));
      assert(approve_wheels_locally(second, true));
      step(241, zero);
      step(260, motion);
      assert(motor_driver.moving);
    }
    return;
  }
  if (test == "rearm_turn_transition") {
    step(140, [] {
      assert(write_axis(ADDR_CMD_VEL_LINEAR_X, 2));
      assert(write_axis(ADDR_CMD_VEL_ANGULAR_Z, 0));
    });
    assert(motor_driver.moving && wheels_armed);
    step(160, [] {
      assert(write_axis(ADDR_CMD_VEL_LINEAR_X, 0));
      assert(write_axis(ADDR_CMD_VEL_ANGULAR_Z, 3));
    });
    assert(motor_driver.moving && wheels_armed);
    step(180, [] { assert(write_axis(ADDR_CMD_VEL_ANGULAR_Z, 0)); });
    assert_locked();
    assert(!motor_driver.moving);
    return;
  }
  if (test == "rearm_partial_stop") {
    // X=0 must never leave the preceding Z=3 active.
    step(140, [] { assert(write_axis(ADDR_CMD_VEL_LINEAR_X, 0)); });
    assert_locked();
    assert(motor_driver.attempted_at == 140 && !motor_driver.tried_motion);
    step(160, reject_motion);
    assert(!motor_driver.moving);
    return;
  }
  if (test == "rearm_inactive_motion") {
    control_items.cmd_vel_angular[0] = -1;
    step(140);
    assert_locked();
    assert(!motor_driver.moving);
    return;
  }
  step(220);  // The previous session expires with the link still up.
  assert_locked();
  assert(!motor_driver.moving);
  assert(!approve_wheels_locally(first, true));

  if (test == "rearm_no_new_beat" || test == "rearm_one_axis" ||
      test == "rearm_no_output" || test == "rearm_before_output") {
    if (test != "rearm_no_new_beat") ++control_items.heart_beat;
    if (test == "rearm_one_axis")
      step(221, [] { assert(write_axis(ADDR_CMD_VEL_LINEAR_X, 0)); });
    else step(221, zero);
    if (test == "rearm_no_output") {
      for (uint32_t t = 222; t < 226; ++t) sample(t);
    } else {
      step(240);
      if (test == "rearm_before_output") observe_wheels(239, {true, 0, 0, 0}, {true, 0, 0, 0});
      for (uint32_t t = 250; t <= 310; t += 20) sample(t);
    }
    assert(!request_wheel_review());
    assert_locked();
    return;
  }

  if (test == "rearm_after_link_loss") {
    step(520);  // Last heartbeat at 20 ms.
    assert(!control_items.is_connect_ros2_node);
    step(521);
    ++control_items.heart_beat;
    step(522, zero);
    assert(control_items.is_connect_ros2_node);
    assert_locked();
    const auto renewed = stopped_review(540);
    assert(renewed != first && !approve_wheels_locally(first, true));
    assert(approve_wheels_locally(renewed, true));
    step(621, zero);
    step(622, motion);
    step(640);
    assert(motor_driver.moving);
    return;
  }
  const auto review = stopped_review(240);
  assert(review != first);
  if (test == "rearm_held_approval") {
    assert(approve_wheels_locally(review, true));
    step(321, zero);
    for (uint32_t t = 340; t < 420; t += 20) {
      sample(t);
      assert(wheels_armed);
    }
    step(420);
    assert_locked();
    return;
  }
  if (test == "rearm_before_motion" || test == "rearm_before_motion_timeout") {
    step(321, zero);
    assert(approve_wheels_locally(review, true));
    if (test == "rearm_before_motion") {
      observe_wheels(321, {true, 0, 1, 0}, {true, 0, 0, 0});
    } else {
      for (uint32_t t = 340; t < 420; t += 20) step(t, zero);
      step(420);  // A fresh output and two valid commands cannot replace a read.
    }
    assert_locked();
    reject_motion();
    return;
  }
  if (test == "rearm_approved") {
    assert(!approve_wheels_locally(first, true));  // No replay across stops.
    assert(approve_wheels_locally(review, true));
    step(339, zero);
    step(340);
    assert(!motor_driver.moving);  // Approval did not restore the previous goal.
    step(360, motion);
    assert(motor_driver.moving);
    step(460);
    assert_locked();
    return;
  }
  if (test == "rearm_no_independent_stop") {
    assert(!approve_wheels_locally(review, false));
  } else if (test == "rearm_wrong_review") {
    assert(!approve_wheels_locally(review + 1, true));
    assert_locked();
    return;
  } else if (test == "rearm_residual_register") {
    control_items.cmd_vel_angular[2] = 1;
  } else if (test == "rearm_linear_y") {
    control_items.cmd_vel_linear[1] = 1;
  } else if (test == "rearm_linear_z") {
    control_items.cmd_vel_linear[2] = -1;
  } else if (test == "rearm_angular_x") {
    control_items.cmd_vel_angular[0] = 1;
  } else if (test == "rearm_angular_y") {
    control_items.cmd_vel_angular[1] = -1;
  } else if (test == "rearm_failed_output") {
    step(321, zero);
    motor_driver.deliver = false;
    step(340, zero);
    motor_driver.deliver = true;
  } else if (test == "rearm_lost_motor") {
    motors_connected = false;
    step(321);
    motors_connected = true;
  } else if (test == "rearm_lost_link") {
    set_connection_state_with_ros2_node(false);
    step(321);
  } else if (test == "rearm_rejected_motion") {
    step(321, reject_motion);
  } else if (test == "rearm_debug") {
    control_items.debug_mode = true;
  } else if (test == "rearm_rc100") {
    goal_velocity_from_rc100[0] = .05f;
  } else if (test == "rearm_button") {
    goal_velocity_from_button[1] = .7f;
  } else if (test == "rearm_stale_axis") {
    step(340, zero);  // Even a replacement at the deadline is too late.
  } else if (test == "rearm_delayed_approval" ||
             test == "rearm_stale_output" || test == "rearm_stale_read" ||
             test == "rearm_stale_review" || test == "rearm_stale_heartbeat") {
    step(321, zero);
    const uint32_t end = test == "rearm_stale_heartbeat" ? 740 : 420;
    for (uint32_t t = 340; t <= end; t += 20) {
      now = t;
      if (test != "rearm_stale_output") step(t, zero);
      if (test != "rearm_stale_read")
        observe_wheels(t, {true, 0, 0, 0}, {true, 0, 0, 0});
      if (test == "rearm_stale_heartbeat" && t < end)
        assert(request_wheel_review());
    }
    if (test == "rearm_stale_review") {
      const auto replacement = request_wheel_review();
      assert(replacement && replacement != review);
    } else if (test != "rearm_delayed_approval") {
      assert(!request_wheel_review());
    }
  } else {
    WheelReading left{true, 0, 0, 0}, right = left;
    step(321);
    auto started = now;
    if (test == "rearm_left_missing") left.valid = false;
    else if (test == "rearm_right_missing") right.valid = false;
    else if (test == "rearm_left_speed") left.velocity = 1;
    else if (test == "rearm_right_speed") right.velocity = -1;
    else if (test == "rearm_left_goal") left.goal = 1;
    else if (test == "rearm_right_goal") right.goal = -1;
    else if (test == "rearm_creep") right.ticks = -3;
    else if (test == "rearm_counter_extremes") left.ticks = INT32_MIN;
    else if (test == "rearm_duplicate") --started;
    else if (test == "rearm_future") ++started;
    else assert(false);
    observe_wheels(started, left, right);
  }
  assert(!approve_wheels_locally(review, true));
  assert_locked();
}
