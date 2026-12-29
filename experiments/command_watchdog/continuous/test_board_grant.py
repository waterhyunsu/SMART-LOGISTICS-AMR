"""A zero ACK cannot replace the board's independent goal readback."""
import subprocess
from pathlib import Path


def test_board_stop_transition(tmp_path):
    binary = tmp_path / 'probe'
    subprocess.run([
        'g++', '-std=c++17', '-Wall', '-Wextra', '-Werror', '-I',
        str(Path(__file__).resolve().parent), '-x', 'c++', '-', '-o', str(binary),
    ], text=True, check=True, input=r'''
#include "board_grant.hpp"
#include <cassert>
using namespace moveit_guard::continuous;
int main() {
  BoardGrant grant;
  Input in{};
  in.sample=Sample{};
  auto tick=[&](WheelStatus status, int ms, bool stop) {
    in.sample->board_ms=ms;
    in.sample->read_at=ms*1000000LL;
    try {
      grant.check(status,true,in,in.sample->read_at,stop,false);
      return true;
    } catch (const std::invalid_argument &) {return false;}
  };
  WheelStatus locked{WheelStatus::locked,0}, stopping{WheelStatus::stopping,0};
  assert(!BoardGrant::locked({0x4d570100,0}));  // v1 did not verify readback
  assert(!tick({0x4d570100,0},1,false));
  assert(!tick(stopping,1,false));
  assert(!tick(stopping,2,true));
  assert(tick(locked,3,false));
  assert(tick({WheelStatus::approved,7},4,false));
  grant.acknowledged(5);
  in.command=Twist{};
  in.command->stamp=6;
  in.command->linear=.03;
  assert(tick({WheelStatus::ready,7},7,false));
  assert(tick({WheelStatus::commanded,7},8,false));
  in.command.reset();
  auto active=grant;
  assert(tick({WheelStatus::commanded,7},10,true));
  assert(tick({WheelStatus::commanded,7},72,true));
  auto revoked=grant;
  assert(!tick(locked,110,true));  // Never saw "stopping"
  grant=revoked;
  assert(tick(stopping,93,true));
  assert(!tick(locked,111,true));  // No second 100 ms grace
  grant=active;
  assert(!tick({WheelStatus::stopping,7},9,true));
  grant=active;
  assert(tick(stopping,10,true));
  auto saved=grant;
  assert(!tick({WheelStatus::commanded,7},25,true));
  grant=saved;
  assert(!tick(stopping,110,true));
  grant=saved;
  assert(!tick(locked,111,true));
  grant=saved;
  assert(tick(stopping,40,true));
  assert(tick(locked,60,true));
  assert(!tick(stopping,70,true));
  assert(tick(locked,900,true));
}
''')
    subprocess.run([binary], cwd=tmp_path, check=True)


def test_reviewing_only_holds_zero_in_button_trial(tmp_path):
    for trial in (False, True):
        binary = tmp_path / ('trial' if trial else 'default')
        subprocess.run([
            'g++', '-std=c++17', '-Wall', '-Wextra', '-Werror',
            *(['-DMOVEIT_BUTTON_TRIAL'] if trial else []), '-I',
            str(Path(__file__).resolve().parent), '-x', 'c++', '-', '-o', str(binary),
        ], text=True, check=True, input=r'''
#include "board_grant.hpp"
#include <cassert>
using namespace moveit_guard::continuous;
int main() {
  BoardGrant grant;
  Input in{};
  in.sample=Sample{};
  in.sample->read_at=1000000;
  WheelStatus locked{WheelStatus::locked,0}, review{WheelStatus::reviewing,0};
  auto accepts=[&](BoardGrant & g, WheelStatus status, bool beat=true, bool stop=false) {
    try {
      g.check(status,beat,in,in.sample->read_at,stop,false);
      return true;
    } catch (const std::invalid_argument &) {return false;}
  };
  assert(!BoardGrant::locked(review));
  assert(!accepts(grant,review));
  assert(accepts(grant,locked));
#ifndef MOVEIT_BUTTON_TRIAL
  assert(!accepts(grant,review));
#else
  assert(!accepts(grant,{WheelStatus::approved,8}));
  assert(!accepts(grant,review,false));
  assert(!accepts(grant,review,true,true));
  assert(!accepts(grant,{WheelStatus::reviewing,1}));
  assert(!accepts(grant,{0x4d5702ff,0}));
  in.manual=Approval{};
  assert(!accepts(grant,review));
  in.manual.reset();
  for (auto & wheel : in.sample->velocity) {
    wheel=-1;
    assert(!accepts(grant,review));
    wheel=0;
  }
  assert(accepts(grant,review));
  in.command=Twist{};
  for (auto axis : {&Twist::linear,&Twist::angular,&Twist::linear_y,
                    &Twist::linear_z,&Twist::angular_x,&Twist::angular_y}) {
    (*in.command).*axis=.01;
    assert(!accepts(grant,review));
    (*in.command).*axis=0;
  }
  assert(accepts(grant,review));
  assert(!accepts(grant,{WheelStatus::approved,8}));
  assert(accepts(grant,locked));
  auto interrupted=grant;
  assert(accepts(interrupted,locked,false));
  assert(accepts(interrupted,locked));
  assert(!accepts(interrupted,{WheelStatus::approved,8}));
  assert(accepts(grant,{WheelStatus::approved,8}));
  assert(!accepts(grant,review));
  assert(!accepts(grant,{WheelStatus::ready,8}));
  grant.acknowledged(10);
  assert(accepts(grant,{WheelStatus::ready,8}));
  in.command->stamp=11;
  in.command->linear=.01;
  assert(accepts(grant,{WheelStatus::ready,8}));
  in.command.reset();
  assert(!accepts(grant,review));
#endif
}
''')
        subprocess.run([binary], cwd=tmp_path, check=True)
