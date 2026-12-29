// Only this Waffle's USB status channel. The pinned CDC implementation
// copies a full packet into its FIFO or returns zero/-1 without waiting.
// USBSerial::write would retry for >100 ms, and Slave::txStatusPacket
// ignores the write result. Latch backpressure until the board polls it.
#pragma once
#ifdef MOVEIT_MOTOR_TIMER
#include <string.h>
#include "wheel_status.hpp"
#endif
extern "C" int32_t CDC_Itf_Write(uint8_t *, uint32_t);

class WheelPort final : public DYNAMIXEL::USBSerialPortHandler {
  bool tx_ok = true;
#ifdef MOVEIT_MOTOR_TIMER
  // Protocol 2 WRITE: 10 framing bytes + 2 address + 4 data + at most one stuffed FD.
  uint8_t rx[17];
  static constexpr uint8_t invalid = sizeof(rx) + 1;
  uint8_t count = 0;
#endif
public:
  using DYNAMIXEL::USBSerialPortHandler::USBSerialPortHandler;
#ifdef MOVEIT_MOTOR_TIMER
  int read() override {
    const int byte = DYNAMIXEL::USBSerialPortHandler::read();
    if (byte < 0 || count >= sizeof(rx)) count = invalid;
    else rx[count++] = uint8_t(byte);
    return byte;
  }
  // Only inside Slave's CRC-checked write callback. The callback address
  // alone also matches a wider WRITE spanning the entire echo register.
  bool take_echo_write(uint32_t echo) {
    const uint8_t size = count;
    count = invalid;
    if (size < 16 || size > sizeof(rx) || available() != 0) return false;
    uint8_t params[] = {uint8_t(WheelStatus::echo_addr), uint8_t(WheelStatus::echo_addr >> 8),
                        uint8_t(echo), uint8_t(echo >> 8), uint8_t(echo >> 16), uint8_t(echo >> 24)};
    uint8_t expected[sizeof(rx)];
    InfoToMakeDXLPacket_t frame{};
    return begin_make_dxl_packet(&frame, ID_DXL_SLAVE, 2, DXL_INST_WRITE, 0,
                                 expected, sizeof(expected)) == DXL_LIB_OK &&
           add_param_to_dxl_packet(&frame, params, sizeof(params)) == DXL_LIB_OK &&
           end_make_dxl_packet(&frame) == DXL_LIB_OK &&
           frame.generated_packet_length == size && !memcmp(rx, expected, size);
  }
#endif
  size_t write(uint8_t byte) override { return write(&byte, 1); }
  size_t write(uint8_t *data, size_t length) override {
#ifdef MOVEIT_MOTOR_TIMER
    // Slave replies once per request. Never accept an already queued echo.
    count = available() == 0 ? 0 : invalid;
#endif
    if (data && length && length <= INT32_MAX &&
        CDC_Itf_Write(data, length) == int32_t(length)) return length;
    tx_ok = false;
    return 0;
  }
  bool take_tx_ok() {
#ifdef MOVEIT_MOTOR_TIMER
    // Without a reply there is no clean boundary (e.g. fragment, bad CRC).
    // Require a completed exchange before another echo can qualify.
    if (count) count = invalid;
#endif
    const bool ok = tx_ok;
    tx_ok = true;
    return ok;
  }
};
