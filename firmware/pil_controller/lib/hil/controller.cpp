#include "controller.h"

namespace hil {

//port pi_controller.py and plausibility.py.

void PIController::reset() {
  i_term = 0.0f;
}

float PIController::update(float setpoint, float measurement, float dt_s) {
  const float error = setpoint - measurement;
  const float p_term = kp * error;

  const float candidate = i_term + ki * error * dt_s;
  const float unclamped = p_term + candidate;

  const bool high = unclamped > output_max && error > 0.0f;
  const bool low = unclamped < output_min && error < 0.0f;

  if(!high && !low)
  {
    i_term = candidate;
  }

  const float output = fminf(fmaxf(p_term + i_term, output_min), output_max);
  
  return output;
}

bool SensorPlausibility::check(float v_applied, float i_a, float omega_meas) {
  residual_v = v_applied - r_ohm * i_a - ke_v_s_rad * omega_meas;

  if (fabsf(residual_v) > threshold_v) 
  {
    bad_ticks += 1;
  }else
  {
    bad_ticks = 0;
  }

  if (bad_ticks >= hold_ticks)
  {
    faulted = true;
  }

  return faulted;
}

void SensorPlausibility::reset() {

  bad_ticks = 0;
  faulted = false;
  printf("Speed sensor implausible, output disabled until reset\n");

}

}  // namespace hil
