// Milestone 4, step 1: send every received byte straight back, as fast as possible.
//
// scripts/measure_serial_latency.py sends small "ping" messages and times how
// long until the same bytes come back. That round trip is the floor on how
// quickly a controller on this board can ever answer the plant, before it does
// any math at all.

#include <Arduino.h>

#ifndef LOW_LATENCY
#define LOW_LATENCY 1
#endif

namespace {
constexpr uint32_t kBaud = 2000000;  // ignored by native USB, which runs at USB speed
uint8_t buf[256];
}  // namespace

void setup() {
  Serial.setRxBufferSize(1024);
  Serial.begin(kBaud);
#if LOW_LATENCY && !ARDUINO_USB_CDC_ON_BOOT
  // By default the UART driver waits until 120 bytes are in the hardware FIFO,
  // or the line has been idle ~10 byte-times, before handing bytes over. Good
  // for bulk data, bad for small messages. Hand over every byte at once:
  Serial.setRxFIFOFull(1);
  Serial.setRxTimeout(1);
#endif
}

void loop() {
  const int n = Serial.available();
  if (n > 0) {
    const size_t got = Serial.read(buf, n < static_cast<int>(sizeof(buf)) ? n : sizeof(buf));
    Serial.write(buf, got);
  }
}
