// Only this Waffle's USB status channel. The pinned CDC implementation
// copies a full packet into its FIFO or returns zero/-1 without waiting.
// USBSerial::write would retry for >100 ms, and Slave::txStatusPacket
// ignores the write result. Latch backpressure until the board polls it.
#pragma once
extern "C" int32_t CDC_Itf_Write(uint8_t *, uint32_t);

class WheelPort final : public DYNAMIXEL::USBSerialPortHandler {
  bool tx_ok = true;
public:
  using DYNAMIXEL::USBSerialPortHandler::USBSerialPortHandler;
  size_t write(uint8_t byte) override { return write(&byte, 1); }
  size_t write(uint8_t *data, size_t length) override {
    if (data && length && length <= INT32_MAX &&
        CDC_Itf_Write(data, length) == int32_t(length)) return length;
    tx_ok = false;
    return 0;
  }
  bool take_tx_ok() {
    const bool ok = tx_ok;
    tx_ok = true;
    return ok;
  }
};
