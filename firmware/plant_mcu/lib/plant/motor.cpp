#include "motor.h"

namespace plant {

MotorState derivatives(const MotorState& x, const MotorInputs& u, const DCMotorParams& p) {
  //port derivatives() from dc_motor.py. Return {di_a_dt, domega_dt}.

  float i_a = x.i_a;
  float omega = x.omega_rad_s;

  float di_a_dt = (u.v_applied - p.R_ohm * i_a - p.Ke_v_per_rad_s * omega) / p.L_h;

  float domega_dt = (p.Kt_nm_per_a * i_a - p.b_nm_s_per_rad * omega - u.t_load_nm) / p.J_kg_m2;
  return {di_a_dt, domega_dt};
}

}  // namespace plant
