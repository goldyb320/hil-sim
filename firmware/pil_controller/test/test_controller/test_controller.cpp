// Controller and protocol tests on the PC (pio test -e native).
// Same cases and numbers as tests/test_pi_controller.py and tests/test_plausibility.py.
#include <unity.h>

#include "controller.h"
#include "protocol.h"

using namespace hil;

void setUp() {}
void tearDown() {}

static PIController make_pi() { return PIController{0.05f, 0.5f, -12.0f, 12.0f}; }

static void test_p_only_output() {
  PIController c{0.05f, 0.0f, -12.0f, 12.0f};
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 5.0f, c.update(100.0f, 0.0f, 0.001f));  // 0.05 * 100
}

static void test_integral_accumulates_in_volts() {
  PIController c{0.0f, 0.5f, -12.0f, 12.0f};
  float v = 0.0f;
  for (int k = 0; k < 10; ++k) v = c.update(100.0f, 0.0f, 0.001f);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.5f, v);  // 0.5 * 100 * 10 * 0.001
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.5f, c.i_term);
}

static void test_output_clamped() {
  PIController c = make_pi();
  TEST_ASSERT_EQUAL_FLOAT(12.0f, c.update(10000.0f, 0.0f, 0.001f));
  TEST_ASSERT_EQUAL_FLOAT(-12.0f, c.update(-10000.0f, 0.0f, 0.001f));
}

static void test_anti_windup_freezes_integral_while_saturated() {
  PIController c = make_pi();
  for (int k = 0; k < 1000; ++k) c.update(10000.0f, 0.0f, 0.001f);  // pinned at +12 V
  TEST_ASSERT_TRUE(c.i_term < 1.0f);  // without anti-windup it would be ~5000 V
}

static void test_changing_ki_does_not_kick_the_output() {
  PIController c = make_pi();
  c.i_term = 5.0f;
  const float before = c.update(500.0f, 500.0f, 0.001f);
  c.ki = 1.0f;
  const float after = c.update(500.0f, 500.0f, 0.001f);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, before, after);
}

static void test_reset_clears_integral() {
  PIController c = make_pi();
  c.i_term = 3.0f;
  c.reset();
  TEST_ASSERT_EQUAL_FLOAT(0.0f, c.i_term);
}

// ---- plausibility: same hand numbers as the Python tests ----

static void test_plausibility_residual_and_healthy() {
  SensorPlausibility d;
  for (int k = 0; k < 1000; ++k) TEST_ASSERT_FALSE(d.check(7.05f, 2.05f, 500.0f));
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.0f, d.residual_v);
  d.check(5.05f, 2.05f, 500.0f);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, -2.0f, d.residual_v);
}

static void test_plausibility_trips_after_exactly_hold_ticks() {
  SensorPlausibility d;
  for (int k = 0; k < 19; ++k) TEST_ASSERT_FALSE(d.check(5.05f, 2.05f, 500.0f));
  TEST_ASSERT_TRUE(d.check(5.05f, 2.05f, 500.0f));
}

static void test_plausibility_positive_residual_trips() {
  SensorPlausibility d;
  for (int k = 0; k < 20; ++k) d.check(9.05f, 2.05f, 500.0f);
  TEST_ASSERT_TRUE(d.faulted);
}

static void test_plausibility_good_tick_resets_count() {
  SensorPlausibility d;
  for (int k = 0; k < 10; ++k) d.check(5.05f, 2.05f, 500.0f);
  d.check(7.05f, 2.05f, 500.0f);
  for (int k = 0; k < 10; ++k) TEST_ASSERT_FALSE(d.check(5.05f, 2.05f, 500.0f));
}

static void test_plausibility_latches_until_reset() {
  SensorPlausibility d;
  for (int k = 0; k < 20; ++k) d.check(5.05f, 2.05f, 500.0f);
  for (int k = 0; k < 100; ++k) TEST_ASSERT_TRUE(d.check(7.05f, 2.05f, 500.0f));
  d.reset();
  TEST_ASSERT_FALSE(d.faulted);
  TEST_ASSERT_EQUAL_UINT32(0, d.bad_ticks);
  TEST_ASSERT_FALSE(d.check(7.05f, 2.05f, 500.0f));
}

// ---- protocol layout (written for you; checks the byte offsets) ----

static void test_sensor_round_trip_and_layout() {
  SensorMsg in{42, 0.5f, 500.0f, 2.0f, 12.0f};
  uint8_t buf[kSensorSize];
  pack_sensor(in, buf);
  TEST_ASSERT_EQUAL_HEX8(kMsgSensor, buf[0]);
  TEST_ASSERT_EQUAL_HEX8(42, buf[1]);  // seq little-endian: low byte first
  SensorMsg out;
  TEST_ASSERT_TRUE(unpack_sensor(buf, sizeof(buf), &out));
  TEST_ASSERT_EQUAL_UINT32(42, out.seq);
  TEST_ASSERT_EQUAL_FLOAT(500.0f, out.omega);
  TEST_ASSERT_EQUAL_FLOAT(12.0f, out.v_bus);
  TEST_ASSERT_FALSE(unpack_sensor(buf, sizeof(buf) - 1, &out));  // wrong length
}

static void test_command_layout() {
  CommandMsg c{7, 3.25f, 500.0f, 0.05f, 0.5f, kStatusSensorFault};
  uint8_t buf[kCommandSize];
  pack_command(c, buf);
  TEST_ASSERT_EQUAL_HEX8(kMsgCommand, buf[0]);
  TEST_ASSERT_EQUAL_HEX8(7, buf[1]);
  TEST_ASSERT_EQUAL_HEX8(kStatusSensorFault, buf[21]);
  // 3.25f is 0x40500000 -> bytes 00 00 50 40 at offset 5
  TEST_ASSERT_EQUAL_HEX8(0x50, buf[7]);
  TEST_ASSERT_EQUAL_HEX8(0x40, buf[8]);
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_p_only_output);
  RUN_TEST(test_integral_accumulates_in_volts);
  RUN_TEST(test_output_clamped);
  RUN_TEST(test_anti_windup_freezes_integral_while_saturated);
  RUN_TEST(test_changing_ki_does_not_kick_the_output);
  RUN_TEST(test_reset_clears_integral);
  RUN_TEST(test_plausibility_residual_and_healthy);
  RUN_TEST(test_plausibility_trips_after_exactly_hold_ticks);
  RUN_TEST(test_plausibility_positive_residual_trips);
  RUN_TEST(test_plausibility_good_tick_resets_count);
  RUN_TEST(test_plausibility_latches_until_reset);
  RUN_TEST(test_sensor_round_trip_and_layout);
  RUN_TEST(test_command_layout);
  return UNITY_END();
}
