"""Private packets and synthetic timestamps only. No ROS node or device."""
from pathlib import Path
import subprocess

import pytest


def test_f75_proof_clocks(tmp_path):
    include = Path('/opt/ros/jazzy/include')
    if not include.is_dir():
        pytest.skip('requires Jazzy headers')
    binary = tmp_path/'field_proof'
    code = r"""
#include "field_proof.hpp"
#include <cassert>
using namespace moveit_guard::continuous;
int main() {
  constexpr int64_t ms=1000000, t=1000*ms;
  Visibility v{Goal{1},Goal{2},t-180*ms+1,true,t-90*ms};
  assert(v.current(t) && !v.current(t+1));
  v.observed_ns=t-120*ms;
  assert(!v.current(t+10*ms));
  v.decision_ns.reset();
  assert(!v.current(t)); // original contract
  int fd[2];
  assert(!socketpair(AF_UNIX,SOCK_SEQPACKET,0,fd));
  LegPlan leg{Goal{1},Goal{2},"test",1.2};
  FieldProof f(fd[1],leg,true), old(fd[1],leg);
  const auto now=local_time().mono, source=now-120*ms, decision=now-20*ms;
  auto attempt=[&](FieldProof &proof,std::string phase,int seq,int64_t stamp,
                   int64_t when,int64_t grant=0,std::string suffix="") {
    std::string wire="proof "+link_hex(leg.goal_id)+" "+link_hex(leg.plan_id)+" "+phase+
      " "+std::to_string(seq)+" "+std::to_string(stamp)+" "+std::to_string(grant)+
      (when ? " "+std::to_string(when) : "")+suffix;
    assert(send(fd[0],wire.data(),wire.size(),0)==ssize_t(wire.size()));
    try {
      const auto value=proof.take(phase,seq);
      assert(value.view.observed_ns==stamp && value.view.decision_ns.value_or(0)==when);
      return true;
    } catch (const std::invalid_argument &) {return false;}
  };
  assert(!attempt(old,"bind",0,source,0));
  assert(!attempt(old,"bind",0,decision,decision));
  assert(attempt(old,"bind",0,decision,0));
  assert(!attempt(f,"bind",0,source,0));
  assert(!attempt(f,"bind",0,source,decision,0," extra"));
  assert(!attempt(f,"bind",0,source,decision,0," 0"));
  assert(!attempt(f,"bind",0,now-180*ms,decision));
  assert(!attempt(f,"bind",0,source,now-100*ms));
  assert(!attempt(f,"bind",0,source,now+1000*ms));
  assert(!attempt(f,"bind",0,decision+1,decision));
  assert(attempt(f,"bind",0,source,decision));
  assert(!attempt(f,"preflight",1,source+1,decision));
  assert(attempt(f,"preflight",1,source,decision));
  assert(!attempt(f,"preflight",2,source,decision));
  assert(!attempt(f,"tick",1,source,decision));
  assert(attempt(f,"tick",1,source,decision+1));
  assert(!attempt(f,"tick",2,source-1,decision+2));
  assert(!attempt(f,"tick",2,source,decision));
  assert(!attempt(f,"tick",2,source,decision+2,now-100*ms));
  assert(attempt(f,"tick",2,source,decision+2,decision));
  assert(!attempt(f,"tick",3,source,decision+3,decision+1));
  assert(!attempt(f,"stop",3,source,decision+2));
  assert(attempt(f,"stop",3,source+1,decision+3));
  assert(attempt(f,"release",3,source+1,decision+3));
  FieldProof onboard(fd[1],leg,true,true);
  const auto state=" "+std::to_string(now-60*ms);
  assert(!attempt(onboard,"bind",0,source,decision));
  assert(!attempt(onboard,"bind",0,source,decision,0," 0"));
  assert(!attempt(onboard,"bind",0,source,decision,0," "+std::to_string(now-100*ms)));
  assert(attempt(onboard,"bind",0,source,decision,0,state));
  assert(attempt(onboard,"preflight",1,source,decision,0,state));
  assert(!attempt(onboard,"tick",1,source,decision+1,0," "+std::to_string(now-61*ms)));
  assert(attempt(onboard,"tick",1,source,decision+1,0,state));
  Visibility life{Goal{1},Goal{2},t-120*ms,true,t-5*ms,t-95*ms};
  assert(life.current(t) && !life.current(t+5*ms));
  close(fd[0]); close(fd[1]);
}
"""
    subprocess.run(['g++', '-std=c++17', '-O2', '-Wall', '-Wextra', '-Werror',
                    *(f'-isystem{p}' for p in sorted(include.iterdir()) if p.is_dir()),
                    '-I', Path(__file__).parent, '-x', 'c++', '-', '-o', binary],
                   input=code, text=True, check=True)
    subprocess.run([binary], timeout=5, check=True)
