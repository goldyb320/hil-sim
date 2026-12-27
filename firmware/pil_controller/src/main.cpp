// PIL controller firmware: the ESP32 side of the hil-sim rig (Milestone 4).
//
// What it does, forever:
//   1. read whatever bytes have arrived on Serial
//   2. hand them to the FrameReader; when a SENSOR frame completes:
//        run the plausibility check and the PI controller (lib/hil/controller),
//        send back a COMMAND frame answering that sequence number
//      when a PARAMS frame completes: take the new setpoint and gains
//   3. show status on the RGB LED
//
// It has no clock of its own for control: like sil_controller.py, it reacts to
// each SENSOR message (the plant's 1 kHz tick), so dt is the plant's tick.
//
// Between runs the board is not reset (it stays powered), so when no SENSOR
// message arrives for kIdleResetMs it starts a fresh session: controller,
// plausibility latch and setpoint/gains go back to their initial values.
//
// NEVER Serial.print() in this firmware: Serial is the link to the plant, and
// any text would arrive as garbage frames. Use the LED for status.
//
// LED: blue = waiting for the plant, green = running, red = sensor fault latched.
// (DevKitC-1 v1.0 has the RGB LED on GPIO48; on v1.1 it moved to GPIO38. If
// yours stays dark, that's why; it doesn't affect anything else.)

#include <Arduino.h>

#include "controller.h"
#include "framing.h"
#include "protocol.h"

namespace {

constexpr uint32_t kBaud = 2000000;         // must match sil_plant.py --baud (2 Mbaud)
constexpr float kDt = 0.001f;               // plant tick: 1 kHz
constexpr uint32_t kIdleResetMs = 500;      // no SENSOR this long = new session
constexpr float kInitialSetpoint = 500.0f;  // same defaults as sil_controller.py
constexpr float kInitialKp = 0.05f;
constexpr float kInitialKi = 0.5f;

hil::FrameReader reader;
hil::PIController ctrl{kInitialKp, kInitialKi, -12.0f, 12.0f};
hil::SensorPlausibility detector;
float setpoint = kInitialSetpoint;
float v_prev = 0.0f;  // voltage sent last tick: it caused the current measured now
uint32_t last_sensor_ms = 0;
bool running = false;

// Preallocated buffers: nothing is allocated after setup().
uint8_t tx_payload[hil::kCommandSize];
uint8_t tx_frame[hil::kMaxFrame];
uint8_t rx_chunk[64];

void set_led(uint8_t r, uint8_t g, uint8_t b) {
#ifdef RGB_BUILTIN
  rgbLedWrite(RGB_BUILTIN, r, g, b);
#endif
}

void start_new_session() {
  ctrl.kp = kInitialKp;
  ctrl.ki = kInitialKi;
  ctrl.reset();
  detector.reset();
  setpoint = kInitialSetpoint;
  v_prev = 0.0f;
  running = false;
  set_led(0, 0, 16);  // blue: waiting
}

void handle_sensor(const hil::SensorMsg& s) {
  // Same order as sil_controller.py / fake_board.py.
  ctrl.output_min = -s.v_bus;
  ctrl.output_max = s.v_bus;

  bool faulted = detector.check(v_prev, s.i_a, s.omega);
  float v = ctrl.update(setpoint, s.omega, kDt);
  if (faulted)
  {
    v = 0.0f;
  }
  v_prev = v;

  hil::CommandMsg cmd{};
  cmd.seq = s.seq;  // answer this exact SENSOR message
  cmd.v_cmd = v;
  cmd.setpoint = setpoint;
  cmd.kp = ctrl.kp;
  cmd.ki = ctrl.ki;
  cmd.status = faulted ? hil::kStatusSensorFault : 0;
  hil::pack_command(cmd, tx_payload);
  const size_t n = hil::encode_frame(tx_payload, sizeof(tx_payload), tx_frame, sizeof(tx_frame));
  if (n > 0) Serial.write(tx_frame, n);

  if (faulted) {
    set_led(16, 0, 0);  // red
  } else if (!running) {
    set_led(0, 16, 0);  // green
  }
  running = true;
}

void handle_payload(const uint8_t* p, size_t len) {
  if (len == 0) return;
  hil::SensorMsg s;
  hil::ParamsMsg prm;
  if (hil::unpack_sensor(p, len, &s)) {
    last_sensor_ms = millis();
    handle_sensor(s);
  } else if (hil::unpack_params(p, len, &prm)) {
    setpoint = prm.setpoint;
    ctrl.kp = prm.kp;
    ctrl.ki = prm.ki;
  }
  // anything else: ignore (the plant counts what it sends; nothing to do here)
}

}  // namespace

void setup() {
  // Bigger receive buffer, set before begin(). At 2 Mbaud a byte arrives
  // every ~5 us; the buffer rides out any moment loop() is busy.
  Serial.setRxBufferSize(1024);
  Serial.begin(kBaud);
#if !ARDUINO_USB_CDC_ON_BOOT
  // UART latency: by default the driver waits until 120 bytes are in the
  // hardware FIFO (or a pause of ~10 byte-times) before handing data over,
  // which would hold a 25-byte SENSOR frame back. Ask for every byte at once.
  Serial.setRxFIFOFull(1);
  Serial.setRxTimeout(1);
#endif
  start_new_session();
}

void loop() {
  int avail = Serial.available();
  while (avail > 0) {
    const size_t want = avail < static_cast<int>(sizeof(rx_chunk)) ? avail : sizeof(rx_chunk);
    const size_t got = Serial.read(rx_chunk, want);
    for (size_t i = 0; i < got; ++i) {
      if (reader.push(rx_chunk[i])) handle_payload(reader.payload(), reader.payload_len());
    }
    avail = Serial.available();
  }

  if (running && millis() - last_sensor_ms > kIdleResetMs) start_new_session();
}
