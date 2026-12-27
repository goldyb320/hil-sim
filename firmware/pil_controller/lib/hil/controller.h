// The speed controller, ported from Python to C++ for the ESP32.
//   PIController       <- src/hil_sim/control/pi_controller.py
//   SensorPlausibility <- src/hil_sim/control/plausibility.py
//
// Rules for code that runs in the control loop on an MCU:
//   * float, not double: the ESP32-S3 FPU is single precision; double math is
//     done in software and is many times slower. Write constants as 0.5f.
//   * no heap (new/malloc/std::vector/String) and no blocking calls
//   * no Serial.print: Serial IS the link to the plant; text would corrupt it
// Pure C++ (no Arduino), so it also builds and tests on the PC.
#pragma once

#include <stdint.h>
#include <math.h>
#include <stdio.h>

namespace hil {

struct PIController {
  float kp;
  float ki;
  float output_min;
  float output_max;
  float i_term = 0.0f;  // integral term, stored in volts (bumpless Ki changes)

  void reset();
  // One control step. Conditional-integration anti-windup, same as the Python.
  float update(float setpoint, float measurement, float dt_s);
};

struct SensorPlausibility {
  float r_ohm = 1.0f;
  float ke_v_s_rad = 0.01f;
  float threshold_v = 0.5f;
  uint32_t hold_ticks = 20;

  uint32_t bad_ticks = 0;
  bool faulted = false;
  float residual_v = 0.0f;

  // One tick. Returns true once faulted (latched until reset()).
  bool check(float v_applied, float i_a, float omega_meas);
  void reset();
};

}  // namespace hil
