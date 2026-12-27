// Plant model tests on the PC (pio test -e native).
// Expected numbers come from the Python plant (dc_motor.py + rk4_step, float64),
// generated 2026-12-23. The C++ port is float32, so trajectories match to ~1e-3,
// not exactly. If you change the Python model, regenerate these numbers.
#include <math.h>
#include <unity.h>

#include "motor.h"
#include "rk4.h"

using namespace plant;

void setUp() {}
void tearDown() {}

static const DCMotorParams P;

static void check_close(float expected, float actual, float rel, float abs_tol) {
  TEST_ASSERT_FLOAT_WITHIN(rel * fabsf(expected) + abs_tol, expected, actual);
}

// ---- derivatives: same inputs, same answers as Python ----

static void test_at_rest_with_no_voltage_nothing_happens() {
  const MotorState dx = derivatives({0.0f, 0.0f}, {0.0f, 0.0f}, P);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, dx.i_a);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, dx.omega_rad_s);
}

static void test_derivatives_match_python() {
  MotorState dx = derivatives({0.0f, 0.0f}, {12.0f, 0.0f}, P);
  check_close(24000.0f, dx.i_a, 1e-5f, 1e-3f);
  check_close(0.0f, dx.omega_rad_s, 0.0f, 1e-3f);

  dx = derivatives({2.0f, 500.0f}, {7.05f, 0.02f}, P);
  check_close(100.0f, dx.i_a, 1e-3f, 0.05f);  // small difference of large numbers: float32 shows
  check_close(-50.0f, dx.omega_rad_s, 1e-3f, 0.05f);

  dx = derivatives({-3.0f, -200.0f}, {-6.0f, 0.0f}, P);
  check_close(-2000.0f, dx.i_a, 1e-4f, 0.05f);
  check_close(-2980.0f, dx.omega_rad_s, 1e-4f, 0.05f);
}

static void test_steady_state_matches_hand_calculation() {
  // Both derivatives zero at V = 12 V, no load (same algebra as the Python test).
  const float v = 12.0f;
  const float omega_ss =
      P.Kt_nm_per_a * v / (P.R_ohm * P.b_nm_s_per_rad + P.Kt_nm_per_a * P.Ke_v_per_rad_s);
  const float i_ss = (v - P.Ke_v_per_rad_s * omega_ss) / P.R_ohm;
  const MotorState dx = derivatives({i_ss, omega_ss}, {v, 0.0f}, P);
  TEST_ASSERT_FLOAT_WITHIN(1.0f, 0.0f, dx.i_a);  // 1 A/s is tiny next to 24000 A/s at a step
  TEST_ASSERT_FLOAT_WITHIN(1.0f, 0.0f, dx.omega_rad_s);
}

// ---- RK4 ----

static void test_one_rk4_step_matches_python() {
  const MotorInputs u{12.0f, 0.0f};
  auto f = [&](const MotorState& s) { return derivatives(s, u, P); };
  const MotorState x1 = rk4_step(f, MotorState{}, 1e-4f);
  check_close(2.175128f, x1.i_a, 1e-5f, 1e-6f);
  check_close(0.11239762f, x1.omega_rad_s, 1e-5f, 1e-7f);
}

static void test_rk4_exact_for_constant_derivative() {
  // dx/dt = constant: RK4 (and any consistent method) must give x + c*dt exactly.
  auto f = [](const MotorState&) { return MotorState{3.0f, -2.0f}; };
  const MotorState x1 = rk4_step(f, MotorState{1.0f, 1.0f}, 0.5f);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 2.5f, x1.i_a);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, x1.omega_rad_s);
}

// 2 s at a 100 us step, the step the plant MCU will use:
//   0.0-0.5 s 12 V no load; 0.5-1.0 s load 0.02 N*m; 1.0-1.5 s 6 V; 1.5-2.0 s -6 V no load
struct Sample {
  float t_s, i_a, omega;
};
static const Sample kPython[] = {
    {0.001f, 10.3434778f, 6.80208461f},   {0.010f, 10.9632118f, 109.182905f},
    {0.050f, 7.34425272f, 469.242005f},   {0.200f, 1.69491615f, 1031.30834f},
    {0.500f, 0.193805815f, 1180.65748f},  {0.600f, 1.4049502f, 1059.15271f},
    {1.000f, 2.08704291f, 991.289635f},   {1.100f, -0.139475189f, 612.841526f},
    {1.500f, 2.00203222f, 399.777708f},   {1.600f, -3.70127116f, -231.721315f},
    {2.000f, -0.122199069f, -587.811964f},
};

static MotorInputs profile(float t) {
  if (t < 0.5f) return {12.0f, 0.0f};
  if (t < 1.0f) return {12.0f, 0.02f};
  if (t < 1.5f) return {6.0f, 0.02f};
  return {-6.0f, 0.0f};
}

static void test_two_second_run_matches_python() {
  const float dt = 1e-4f;
  MotorState x{};
  size_t next = 0;
  const int n = 20000;
  for (int k = 1; k <= n; ++k) {
    const MotorInputs u = profile((k - 1) * dt);  // inputs held over each step
    auto f = [&](const MotorState& s) { return derivatives(s, u, P); };
    x = rk4_step(f, x, dt);
    const int sample_step = static_cast<int>(lroundf(kPython[next].t_s / dt));
    if (k == sample_step) {
      // float32 vs float64 over up to 20,000 steps: 0.1% plus a small floor
      check_close(kPython[next].i_a, x.i_a, 1e-3f, 0.01f);
      check_close(kPython[next].omega, x.omega_rad_s, 1e-3f, 0.1f);
      if (++next == sizeof(kPython) / sizeof(kPython[0])) break;
    }
  }
  TEST_ASSERT_EQUAL_size_t(sizeof(kPython) / sizeof(kPython[0]), next);
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_at_rest_with_no_voltage_nothing_happens);
  RUN_TEST(test_derivatives_match_python);
  RUN_TEST(test_steady_state_matches_hand_calculation);
  RUN_TEST(test_one_rk4_step_matches_python);
  RUN_TEST(test_rk4_exact_for_constant_derivative);
  RUN_TEST(test_two_second_run_matches_python);
  return UNITY_END();
}
