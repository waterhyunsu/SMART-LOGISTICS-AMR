"""Active-low contact input contract. Synthetic GPIOs, no board or pin selection."""
import subprocess
from pathlib import Path

import pytest


@pytest.mark.parametrize('pins', [(3, 4), (2, 2), (0, 4), (3, 85)])
def test_pair(tmp_path, pins):
    root = Path(__file__).parent
    src = tmp_path / 'mock.cpp'
    src.write_text("""
#include <cassert>
#include <cstdint>
#define INPUT_PULLUP 2
#define LOW 0
static unsigned calls;
static int levels[16];
static void pinMode(unsigned pin, int mode) {
    assert(mode == INPUT_PULLUP && (pin == 3 || pin == 4));
    ++calls;
}
static int digitalRead(unsigned pin) {return levels[pin];}
#include "wheel_contacts.hpp"
int main() {
    levels[3] = 1;
    levels[4] = 1;
    assert(!wheel_stop_ready() && !wheel_approval_high());
    levels[3] = 0;
    assert(wheel_stop_ready() && !wheel_approval_high());
    levels[4] = 0;
    assert(wheel_stop_ready() && wheel_approval_high());
    levels[3] = 1;
    assert(!wheel_stop_ready());
    assert(calls == 2);
}
""")
    cmd = ['g++', '-std=c++11', '-Wall', '-Wextra', '-Werror', '-I', root,
           f'-DMOVEIT_MONITOR_PIN={pins[0]}', f'-DMOVEIT_APPROVAL_PIN={pins[1]}',
           src, '-o', tmp_path / 'mock']
    compiled = subprocess.run(cmd, capture_output=True, text=True)
    if pins == (3, 4):
        assert not compiled.returncode, compiled.stderr
        subprocess.run([tmp_path / 'mock'], check=True)
    else:
        assert compiled.returncode and 'invalid contact pins' in compiled.stderr
