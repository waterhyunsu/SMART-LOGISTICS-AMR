"""Waffle USB queue backpressure is a stop, not a retry loop."""
import subprocess
from pathlib import Path


def test_status_usb(tmp_path):
    binary = tmp_path / 'usb'
    source = r"""
#include <cassert>
#include <cstdint>
#include <cstddef>
namespace DYNAMIXEL {
struct USBSerialPortHandler {
  explicit USBSerialPortHandler(int) {}
  virtual size_t write(uint8_t) { assert(false); }
  virtual size_t write(uint8_t*,size_t) { assert(false); }
};
}
static int32_t result;
static unsigned attempts;
extern "C" int32_t CDC_Itf_Write(uint8_t *,uint32_t) { ++attempts; return result; }
#include "wheel_transport.hpp"
int main() {
  WheelPort port(0);
  DYNAMIXEL::USBSerialPortHandler &base=port;
  uint8_t packet[8]{};
  assert(port.take_tx_ok());  // poll with no request
  for (result=-1;result<8;++result) {
    attempts=0;
    assert(!base.write(packet,8));
    assert(attempts==1);
    const int32_t saved=result;
    result=1;
    assert(base.write(uint8_t(1))==1);
    assert(!port.take_tx_ok());  // a later success cannot overwrite failure
    assert(port.take_tx_ok());
    result=saved;
  }
  assert(base.write(packet,8)==8);
  assert(port.take_tx_ok());
}
"""
    subprocess.run(['g++', '-std=c++11', '-Wall', '-Wextra', '-Werror',
                    '-I', str(Path(__file__).parent), '-x', 'c++', '-', '-o', str(binary)],
                   input=source, text=True, check=True)
    subprocess.run([binary], cwd=tmp_path, check=True, timeout=2)
