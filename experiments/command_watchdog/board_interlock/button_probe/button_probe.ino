// Diagnostic only. The pinned core's normal main also initializes DXL and EEPROM.
#include <Arduino.h>
#include <bsp.h>
#include <stdio.h>
#ifndef MOVEIT_BUTTON_PROBE_USB_ONLY
#error "Build only with the dedicated offline build.sh and wrapped startup"
#endif

// The offline link redirects the reset handler's call to main here. No setup()
// or loop() is provided, so this sketch cannot use the standard startup path.
extern "C" int __wrap_main(void) {
  bsp_init();  // HAL, clocks and USB CDC
  pinMode(BDPIN_PUSH_SW_1, INPUT);
  pinMode(BDPIN_PUSH_SW_2, INPUT);
  Serial.begin(115200);
  for (;;) {
    if (Serial) {
      const uint8_t raw = getPushButton();
      char row[80];
      const int n = snprintf(row, sizeof(row),
          "MOVEIT_BUTTON_PROBE_V1 ms=%lu raw=%u SW1=%u SW2=%u\r\n",
          static_cast<unsigned long>(millis()), static_cast<unsigned>(raw),
          raw & 1u, (raw >> 1) & 1u);
      if (n > 0 && n < static_cast<int>(sizeof(row))) {
        Serial.write(reinterpret_cast<const uint8_t *>(row), n);
      }
    }
    delay(50);
  }
}
