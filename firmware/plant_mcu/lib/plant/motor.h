// Brushed DC motor model: the C++ port of src/hil_sim/plant/dc_motor.py.
//
// State:  x = [i_a, omega_rad_s]   armature current [A], shaft speed [rad/s]
// Inputs: v_applied [V], t_load_nm [N*m] (load torque opposing motion)
//
//   Electrical: V = L*di/dt + R*i + Ke*omega
//   Mechanical: J*domega/dt = Kt*i - b*omega - T_load
//
// Same MCU rules as the controller: float (the S3's FPU is single precision),
// no heap, no I/O. Pure functions, so it builds and tests on the PC.
#pragma once

namespace plant {

// Same defaults as DCMotorParams in Python (a small 12 V hobby motor).
struct DCMotorParams {
  float R_ohm = 1.0f;
  float L_h = 0.5e-3f;
  float Ke_v_per_rad_s = 0.01f;
  float Kt_nm_per_a = 0.01f;
  float J_kg_m2 = 1e-5f;
  float b_nm_s_per_rad = 1e-6f;
};

struct MotorInputs {
  float v_applied;
  float t_load_nm;
};

// The state vector, with just enough arithmetic that RK4 reads like the Python:
//   x + k1 * (dt / 2)    and    (k1 + 2 * k2) * dt
struct MotorState {
  float i_a = 0.0f;
  float omega_rad_s = 0.0f;
};

inline MotorState operator+(MotorState a, MotorState b) {
  return {a.i_a + b.i_a, a.omega_rad_s + b.omega_rad_s};
}
inline MotorState operator*(MotorState a, float s) { return {a.i_a * s, a.omega_rad_s * s}; }
inline MotorState operator*(float s, MotorState a) { return a * s; }

// dx/dt for the current state and inputs (implemented in motor.cpp).
MotorState derivatives(const MotorState& x, const MotorInputs& u, const DCMotorParams& p);

}  // namespace plant
