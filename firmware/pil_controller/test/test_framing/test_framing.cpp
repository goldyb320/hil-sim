// Framing tests on the PC (pio test -e native). Same vectors as tests/test_framing.py,
// so the C++ and Python versions are known to produce identical bytes.
#include <string.h>
#include <unity.h>

#include "framing.h"

using namespace hil;

void setUp() {}
void tearDown() {}

static void test_crc_check_value() {
  const char* s = "123456789";
  TEST_ASSERT_EQUAL_HEX16(0x29B1, crc16_ccitt(reinterpret_cast<const uint8_t*>(s), 9));
}

static void test_crc_empty_is_init() { TEST_ASSERT_EQUAL_HEX16(0xFFFF, crc16_ccitt(nullptr, 0)); }

struct Vec {
  uint8_t dec[8];
  size_t dec_len;
  uint8_t enc[8];
  size_t enc_len;
};

static const Vec kVectors[] = {
    {{}, 0, {0x01}, 1},
    {{0x00}, 1, {0x01, 0x01}, 2},
    {{0x00, 0x00}, 2, {0x01, 0x01, 0x01}, 3},
    {{0x00, 0x11, 0x00}, 3, {0x01, 0x02, 0x11, 0x01}, 4},
    {{0x11, 0x22, 0x00, 0x33}, 4, {0x03, 0x11, 0x22, 0x02, 0x33}, 5},
    {{0x11, 0x22, 0x33, 0x44}, 4, {0x05, 0x11, 0x22, 0x33, 0x44}, 5},
    {{0x11, 0x00, 0x00, 0x00}, 4, {0x02, 0x11, 0x01, 0x01, 0x01}, 5},
};

static void test_cobs_encode_vectors() {
  for (const Vec& v : kVectors) {
    uint8_t out[16];
    const size_t n = cobs_encode(v.dec, v.dec_len, out, sizeof(out));
    TEST_ASSERT_EQUAL_size_t(v.enc_len, n);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(v.enc, out, n);
  }
}

static void test_cobs_decode_vectors() {
  for (const Vec& v : kVectors) {
    uint8_t out[16];
    size_t n = 99;
    TEST_ASSERT_TRUE(cobs_decode(v.enc, v.enc_len, out, sizeof(out), &n));
    TEST_ASSERT_EQUAL_size_t(v.dec_len, n);
    if (n) TEST_ASSERT_EQUAL_HEX8_ARRAY(v.dec, out, n);
  }
}

static void test_cobs_254_run_round_trips() {
  uint8_t data[600];
  for (size_t i = 0; i < sizeof(data); ++i) data[i] = static_cast<uint8_t>(1 + i % 255);
  const size_t lengths[] = {253, 254, 255, 508, 509, 600};
  for (size_t len : lengths) {
    uint8_t enc[700];
    uint8_t dec[700];
    const size_t n = cobs_encode(data, len, enc, sizeof(enc));
    TEST_ASSERT_TRUE(n > 0);
    TEST_ASSERT_NULL(memchr(enc, 0, n));
    size_t m = 0;
    TEST_ASSERT_TRUE(cobs_decode(enc, n, dec, sizeof(dec), &m));
    TEST_ASSERT_EQUAL_size_t(len, m);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(data, dec, len);
  }
}

static void test_cobs_decode_rejects_malformed() {
  const uint8_t a[] = {0x00};
  const uint8_t b[] = {0x05, 0x11, 0x22};
  const uint8_t c[] = {0x05, 0x11, 0x22, 0x33};  // exactly one byte short
  const uint8_t d[] = {0x03, 0x11};
  const uint8_t e[] = {0x03, 0x11, 0x00};
  uint8_t out[16];
  size_t n;
  TEST_ASSERT_FALSE(cobs_decode(a, sizeof(a), out, sizeof(out), &n));
  TEST_ASSERT_FALSE(cobs_decode(b, sizeof(b), out, sizeof(out), &n));
  TEST_ASSERT_FALSE(cobs_decode(c, sizeof(c), out, sizeof(out), &n));
  TEST_ASSERT_FALSE(cobs_decode(d, sizeof(d), out, sizeof(out), &n));
  TEST_ASSERT_FALSE(cobs_decode(e, sizeof(e), out, sizeof(out), &n));
}

static void test_no_writes_past_capacity() {
  // The C++-only risk: an output buffer that's too small must fail, not overflow.
  const uint8_t data[] = {0x11, 0x22, 0x33, 0x44};
  uint8_t out[8];
  memset(out, 0xEE, sizeof(out));
  TEST_ASSERT_EQUAL_size_t(0, cobs_encode(data, sizeof(data), out, 3));
  for (size_t i = 3; i < sizeof(out); ++i) TEST_ASSERT_EQUAL_HEX8(0xEE, out[i]);

  const uint8_t enc[] = {0x05, 0x11, 0x22, 0x33, 0x44};
  size_t n;
  memset(out, 0xEE, sizeof(out));
  TEST_ASSERT_FALSE(cobs_decode(enc, sizeof(enc), out, 2, &n));
  for (size_t i = 2; i < sizeof(out); ++i) TEST_ASSERT_EQUAL_HEX8(0xEE, out[i]);
}

static void test_frame_reader_round_trip_with_garbage_and_corruption() {
  const uint8_t p1[] = {1, 0, 0, 0, 0x42};
  const uint8_t p2[] = {2, 0, 7};
  uint8_t f1[kMaxFrame], f2[kMaxFrame];
  const size_t n1 = encode_frame(p1, sizeof(p1), f1, sizeof(f1));
  const size_t n2 = encode_frame(p2, sizeof(p2), f2, sizeof(f2));
  TEST_ASSERT_TRUE(n1 > 0 && n2 > 0);

  FrameReader r;
  const char* boot = "rst:0x1 (POWERON_RESET),boot:0x8\r\n";
  for (const char* c = boot; *c; ++c) TEST_ASSERT_FALSE(r.push(static_cast<uint8_t>(*c)));
  for (size_t i = 0; i < n1; ++i) r.push(f1[i]);  // eaten by the garbage in front
  TEST_ASSERT_EQUAL_UINT32(1, r.bad_frames());

  // Corrupt one byte, choosing a flip that can't create a 0x00: that would split
  // the frame into two bad ones (a real effect, but not what this test checks).
  f1[n1 - 3] ^= (f1[n1 - 3] == 0x80) ? 0x40 : 0x80;
  for (size_t i = 0; i < n1; ++i) TEST_ASSERT_FALSE(r.push(f1[i]));
  TEST_ASSERT_EQUAL_UINT32(2, r.bad_frames());

  bool got = false;
  for (size_t i = 0; i < n2; ++i) got = r.push(f2[i]);
  TEST_ASSERT_TRUE(got);
  TEST_ASSERT_EQUAL_size_t(sizeof(p2), r.payload_len());
  TEST_ASSERT_EQUAL_HEX8_ARRAY(p2, r.payload(), sizeof(p2));
}

static void test_python_and_cpp_produce_identical_frames() {
  // Python: encode_frame(bytes([2, 7, 0, 0, 0])).hex()  -> "030207010103a20400"
  // (regenerate with the Python version if the protocol ever changes)
  const uint8_t payload[] = {2, 7, 0, 0, 0};
  const uint8_t expected[] = {0x03, 0x02, 0x07, 0x01, 0x01, 0x03, 0xA2, 0x04, 0x00};
  uint8_t out[kMaxFrame];
  const size_t n = encode_frame(payload, sizeof(payload), out, sizeof(out));
  TEST_ASSERT_EQUAL_size_t(sizeof(expected), n);
  TEST_ASSERT_EQUAL_HEX8_ARRAY(expected, out, n);
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_crc_check_value);
  RUN_TEST(test_crc_empty_is_init);
  RUN_TEST(test_cobs_encode_vectors);
  RUN_TEST(test_cobs_decode_vectors);
  RUN_TEST(test_cobs_254_run_round_trips);
  RUN_TEST(test_cobs_decode_rejects_malformed);
  RUN_TEST(test_no_writes_past_capacity);
  RUN_TEST(test_frame_reader_round_trip_with_garbage_and_corruption);
  RUN_TEST(test_python_and_cpp_produce_identical_frames);
  return UNITY_END();
}
