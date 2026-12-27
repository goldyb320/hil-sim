// Fixed-step RK4: the C++ port of rk4_step in src/hil_sim/sim/integrators.py.
//
// f(x) returns dx/dt; inputs are held constant across the step (zero-order hold).
// A template, so it works with any state type that has + and * float (MotorState
// does), and so the compiler can inline f: no function-pointer call per stage.
// Templates live in headers, so the body goes here, not in a .cpp.
#pragma once

namespace plant {

template <typename State, typename Deriv>
State rk4_step(Deriv f, const State& x, float dt_s) {
  // TODO: port rk4_step() from integrators.py: four slopes k1..k4, then the weighted
  // average. MotorState has + and * float, so it can read almost line for line.
  // Use float literals (2.0f, not 2) so nothing is computed in double.

  State k1 = f(x);
  State k2 = f(x + k1 * (dt_s / 2.0f));
  State k3 = f(x + k2 * (dt_s / 2.0f));
  State k4 = f(x + k3 * dt_s);

  return x + (k1 + k2 * 2.0f + k3 * 2.0f + k4) * (dt_s / 6.0f);

}

}  // namespace plant
