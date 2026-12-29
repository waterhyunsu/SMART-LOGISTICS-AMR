"""Synthetic DIP samples only. No GPIO, power, serial or drive operations."""
import subprocess
from pathlib import Path

import pytest


@pytest.fixture(scope='module')
def probe(tmp_path_factory):
    """Build a host-only C++11 sample driver with undefined behavior checks."""
    binary = tmp_path_factory.mktemp('dip') / 'probe'
    code = r"""
#include <cassert>
#include <string>
#include "approval_input.hpp"
#include "wheel_status.hpp"

static_assert(WheelStatus::timeout_ms == 100, "do not extend the board review");
using Request = DipApproval::Request;

int main(int argc, char **argv) {
  assert(argc == 2);
  const std::string test(argv[1]);
  // All raw polarities are hypothetical, including the second DIP's resting state.
  for (int off : {0, 1, 2, 3}) {
    const int on = off ^ 1;
    DipApproval dip(off, on);
    const uint32_t start = test == "wrap" ? UINT32_MAX - 25 : 40;
    Request q;
    q.id = 1;
    q.started_ms = start;
    q.connection = 11;
    q.task = 13;
    q.stop_epoch = 17;
    q.connected = q.task_active = q.stationary = q.independent_stop_ready = true;
    const auto sample = [&](uint32_t dt, int bits) {
      return dip.sample(start + dt, q, bits);
    };
    if (test == "unconfigured") {
      DipApproval unknown;
      DipApproval both(off, off ^ 3);
      DipApproval invalid(4, 5);
      for (int i=0; i<90; ++i) {
        int bits=i >= 30 ? on : off;
        for (DipApproval *d : {&unknown, &both, &invalid})
          assert(!d->sample(start+i, q, bits));
        assert(!dip.sample(start+i, Request{}, bits));
      }
      continue;
    }
    if (test == "human_wait" || test == "deadline" || test == "last_tick") {
      const uint32_t confirm = test == "human_wait" ? 5000 :
                               test == "deadline" ? 30000 : 29999;
      for (uint32_t i=0; i<=confirm+50; ++i) {
        assert(sample(i, i >= confirm-20 ? on : off) == (i==confirm && confirm<30000));
      }
      continue;
    }
    if (test == "early" || test == "boot_on") {
      if (test == "early") assert(!dip.sample(start-1, Request{}, on));
      for (int i=0; i<120; ++i) assert(!sample(i, i>=35 && i<75 ? off : on));
      continue;
    }
    if (test == "stale_start") q.started_ms -= 1;
    if (test == "future_start") q.started_ms += 1;
    if (test == "no_stop") q.independent_stop_ready = false;
    if (test == "zero_epoch") q.stop_epoch = 0;
    if (test == "no_link") q.connection = 0;
    if (test == "no_task") q.task = 0;
    assert(!sample(0, off));
    q.independent_stop_ready = true;
    if (test == "short_release") {
      assert(!sample(19,off));
      assert(!sample(20,on));
      assert(!sample(40,on));
      continue;
    }
    assert(!sample(10,off));
    assert(!sample(20,off));
    if (test == "late_poll") {
      assert(!sample(41,on));
      assert(!sample(61,on));
      continue;
    }
    if (test == "regression") assert(!sample(19,off));
    assert(!sample(30,on));
    Request changed = q;
    if (test == "changed_request") changed.id = 2;
    if (test == "renew_same_id") changed.started_ms++;
    if (test == "cancel") changed.id = 0;
    if (test == "disconnect") changed.connected = false;
    if (test == "reconnect") changed.connection++;
    if (test == "stop_loss") changed.independent_stop_ready = false;
    if (test == "motion") changed.stationary = false;
    if (test == "new_stop") changed.stop_epoch++;
    if (test == "task_loss") changed.task_active = false;
    if (test == "task_change") changed.task++;
    int bits = on;
    if (test == "dip2") bits ^= 2;
    if (test == "bounce") bits = off;
    if (test == "bad_bits") bits += 256;
    assert(!dip.sample(start+35,changed,bits));
    assert(!sample(40,on));
    assert(!sample(49,on));
    const bool valid = test == "normal" || test == "wrap";
    assert(sample(50,on) == valid);
    assert(!sample(51,on));
    for (int i=52; i<=99; ++i) assert(!sample(i,i<75 ? off : on));
    // A separate request gets no credit for a previous release or a held ON.
    q.id = 3;
    q.started_ms = start+100;
    for (int i=100; i<150; ++i) assert(!sample(i,on));
    q.id = 4;
    q.started_ms = start+150;
    q.connection = 23;
    q.task = 29;
    q.stop_epoch = 31;
    for (int i=150; i<=200; ++i) assert(sample(i,i<180 ? off : on) == (i==200));
    q.id = 1;
    q.started_ms = start+201;
    for (int i=201; i<300; ++i) assert(!sample(i,i<240 ? off : on));
  }
}
"""
    subprocess.run(['g++', '-std=c++11', '-Wall', '-Wextra', '-Werror', '-pedantic',
                    '-fsanitize=undefined', '-fno-sanitize-recover=all',
                    '-I', Path(__file__).parent, '-x', 'c++', '-', '-o', binary],
                   input=code, text=True, check=True)
    return binary


@pytest.mark.parametrize('case', [
    'normal', 'wrap', 'unconfigured', 'boot_on', 'early', 'no_stop', 'short_release',
    'dip2', 'changed_request', 'future_start', 'renew_same_id', 'disconnect', 'stop_loss',
    'regression', 'bad_bits', 'late_poll', 'deadline', 'bounce', 'human_wait', 'last_tick',
    'cancel', 'task_loss', 'task_change', 'motion', 'new_stop', 'reconnect', 'no_link',
    'no_task', 'zero_epoch', 'stale_start',
])
def test_dip_approval(probe, case, tmp_path):
    """Run one isolated input sequence with all simulated DIP polarities."""
    subprocess.run([probe, case], cwd=tmp_path, check=True, timeout=3)
