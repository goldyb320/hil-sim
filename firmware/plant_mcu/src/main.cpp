// Plant MCU, step 5.2a: run the motor model on the board and time it.
//
// Runs the same 2 s test profile as test/test_plant (12 V, load step, 6 V, -6 V) at
// the plant's 100 us step, times every RK4 step with the CPU cycle counter, and
// prints how long a step takes, how much of a 10 kHz budget that is, and the final
// state next to the Python plant's. Open the PlatformIO serial monitor to see it.
//
// (Printing is fine here: there's no protocol on Serial yet. That changes in 5.2b.)

#include <Arduino.h>

#include "motor.h"
#include "rk4.h"

using namespace plant;

namespace {

constexpr float kDt = 1e-4f;  // 100 us plant step = 10 kHz
constexpr int kSteps = 20000;  // 2 s of simulated time
// Python plant (float64) at t = 2.0 s on the same profile:
constexpr float kPyIa = -0.122199069f;
constexpr float kPyOmega = -587.811964f;

const DCMotorParams kParams;

MotorInputs profile(float t) {
  if (t < 0.5f) return {12.0f, 0.0f};
  if (t < 1.0f) return {12.0f, 0.02f};
  if (t < 1.5f) return {6.0f, 0.02f};
  return {-6.0f, 0.0f};
}

void run_once() {
  MotorState x{};
  uint32_t total_cycles = 0;
  uint32_t worst_cycles = 0;
  for (int k = 1; k <= kSteps; ++k) {
    const MotorInputs u = profile((k - 1) * kDt);
    const uint32_t c0 = ESP.getCycleCount();
    x = rk4_step([&](const MotorState& s) { return derivatives(s, u, kParams); }, x, kDt);
    const uint32_t c = ESP.getCycleCount() - c0;
    total_cycles += c;
    if (c > worst_cycles) worst_cycles = c;
  }
  const float mhz = ESP.getCpuFreqMHz();
  const float mean_us = total_cycles / static_cast<float>(kSteps) / mhz;
  const float worst_us = worst_cycles / mhz;
  Serial.printf("RK4 step: mean %.2f us, worst %.2f us (%u cycles at %.0f MHz)\n", mean_us,
                worst_us, static_cast<unsigned>(worst_cycles), mhz);
  Serial.printf("  10 kHz budget (100 us): mean %.1f%%, worst %.1f%%\n", mean_us, worst_us);
  Serial.printf("  state at t=2 s: i_a %.6f A (Python %.6f), omega %.4f rad/s (Python %.4f)\n",
                x.i_a, kPyIa, x.omega_rad_s, kPyOmega);
}

}  // namespace

void setup() {
  Serial.begin(2000000);
  delay(1500);  // time to open the monitor
  Serial.println("plant_mcu 5.2a: motor model benchmark");
}

void loop() {
  run_once();
  delay(2000);
}
