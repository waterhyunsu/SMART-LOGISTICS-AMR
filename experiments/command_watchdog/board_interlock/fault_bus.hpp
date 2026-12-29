// Waffle's single Serial3 master only. Include after Dynamixel2Arduino.h.
// Terminal software inhibit. No UART end(), GPIO changes, motor instructions,
// power feedback or proof that either wheel has stopped.
#pragma once
#include "wheel_watchdog.hpp"

namespace fault_bus {
class Silence {
  const void *port_ = nullptr;
  bool latched_ = false;
  bool disrupted_ = false;

public:
  Silence() = default;
  Silence(const Silence &) = delete;
  Silence &operator=(const Silence &) = delete;
  bool latched() const { return latched_; }

  // Call on terminal fault and reassert before subsequent motor processing.
  // Keep the independent cut requested regardless of the return value.
  // true means only that the same SDK port reports closed without a detected
  // reopen. This cannot block direct UART access or a packet already in flight.
  template<class DXL>
  bool trip(DXL &master) {
    wheel_watchdog::invalidate();
    auto *port = master.getPort();
    if (!latched_) port_ = port;
    else if (port != port_ || (port && port->getOpenState())) disrupted_ = true;
    latched_ = true;
    if (!port) {
      disrupted_ = true;
      return false;
    }
    port->setOpenState(false);
    if (port->getOpenState()) disrupted_ = true;
    return !disrupted_;
  }
};
}  // namespace fault_bus
