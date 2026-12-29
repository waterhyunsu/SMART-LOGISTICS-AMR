"""Jazzy action messages only. No node, DDS discovery, serial port or hardware."""
from pathlib import Path
import subprocess

import pytest


def test_previous_outbound_is_the_only_allowed_nonempty_status(tmp_path):
    include = Path('/opt/ros/jazzy/include')
    if not include.is_dir():
        pytest.skip('requires Jazzy headers')
    binary = tmp_path/'peer_history'
    code = r"""
#include "peer_route.hpp"
#include <cassert>
using namespace moveit_guard::continuous;
int main() {
  using Status=action_msgs::msg::GoalStatus;
  action_msgs::msg::GoalStatusArray msg;
  const Goal previous{3};
  constexpr int64_t started=9000000000LL;
  assert(idle_peer_status(msg,{},started));
  assert(idle_peer_status(msg,previous,started));
  Status entry;
  entry.goal_info.goal_id.uuid=previous;
  entry.goal_info.stamp.sec=8;
  entry.status=Status::STATUS_SUCCEEDED;
  msg.status_list={entry};
  assert(idle_peer_status(msg,previous,started));
  assert(!idle_peer_status(msg,{},started));
  assert(!idle_peer_status(msg,Goal{1},started));
  msg.status_list.push_back(entry);
  assert(!idle_peer_status(msg,previous,started));
  msg.status_list.back().status=Status::STATUS_EXECUTING;
  assert(!idle_peer_status(msg,previous,started));
  msg.status_list.pop_back();
  auto &only=msg.status_list.front();
  for (int status=0; status<=7; ++status) {
    only.status=status;
    assert(idle_peer_status(msg,previous,started)==(status==Status::STATUS_SUCCEEDED));
  }
  only=entry;
  only.goal_info.stamp.sec=0;
  assert(!idle_peer_status(msg,previous,started));
  only.goal_info.stamp.sec=9;
  assert(!idle_peer_status(msg,previous,started));
  only.goal_info.stamp.sec=7;
  only.goal_info.stamp.nanosec=1000000000u;
  assert(!idle_peer_status(msg,previous,started));
}
"""
    subprocess.run(['g++', '-std=c++17', '-O2', '-Wall', '-Wextra', '-Werror',
                    *(f'-isystem{p}' for p in sorted(include.iterdir()) if p.is_dir()),
                    '-I', Path(__file__).parent, '-x', 'c++', '-', '-o', binary],
                   input=code, text=True, check=True)
    subprocess.run([binary], timeout=5, check=True)
