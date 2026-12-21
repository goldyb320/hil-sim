// Serial framing: CRC-16/CCITT + COBS, the C++ port of src/hil_sim/io/framing.py.
//
// Frame on the wire:  COBS( payload + CRC16 little-endian ) + 0x00
//
// Pure C++ (no Arduino), so it also builds and tests on the PC (env:native).
// No heap allocation anywhere: every buffer is passed in with its capacity.
#pragma once

#include <stddef.h>
#include <stdint.h>

namespace hil {

// ---- Ben: the three algorithms (same as the Python versions) ----

// CRC-16/CCITT-FALSE: poly 0x1021, init 0xFFFF, no reflection, no final XOR.
// crc16_ccitt((const uint8_t*)"123456789", 9) == 0x29B1
uint16_t crc16_ccitt(const uint8_t* data, size_t len);

// COBS-encode `len` bytes from `in` into `out` (no 0x00 delimiter appended).
// Returns the encoded length, or 0 if `out_cap` is too small.
// (A valid encoding is never 0 bytes long: even empty input encodes to 1 byte.)
size_t cobs_encode(const uint8_t* in, size_t len, uint8_t* out, size_t out_cap);

// COBS-decode `len` bytes (no delimiter) from `in` into `out`.
// Returns true and sets *out_len on success; false if the input is malformed
// or the result would not fit in `out_cap` bytes.
bool cobs_decode(const uint8_t* in, size_t len, uint8_t* out, size_t out_cap, size_t* out_len);

// ---- Helpers built on them (written for you) ----

// Largest payload we ever frame (a COMMAND is 22 bytes; leave room).
constexpr size_t kMaxPayload = 32;
// Worst case framed size: payload + 2 CRC + 1 COBS overhead + 1 delimiter.
constexpr size_t kMaxFrame = kMaxPayload + 4;

// payload -> complete frame ready to write (CRC, COBS, trailing 0x00).
// Returns the frame length, or 0 if the payload is too big.
size_t encode_frame(const uint8_t* payload, size_t len, uint8_t* out, size_t out_cap);

// Collects received bytes into frames and checks them. Fixed buffers, no heap.
//
//     if (reader.push(byte)) handle(reader.payload(), reader.payload_len());
class FrameReader {
 public:
  // Feed one received byte. Returns true when a complete, CRC-valid payload
  // is ready (valid until the next push()).
  bool push(uint8_t b);

  const uint8_t* payload() const { return payload_; }
  size_t payload_len() const { return payload_len_; }

  uint32_t good_frames() const { return good_; }
  uint32_t bad_frames() const { return bad_; }

 private:
  static constexpr size_t kBufSize = kMaxFrame + 8;
  uint8_t buf_[kBufSize];
  size_t len_ = 0;
  bool overflowed_ = false;
  uint8_t payload_[kMaxPayload + 2];
  size_t payload_len_ = 0;
  uint32_t good_ = 0;
  uint32_t bad_ = 0;
};

}  // namespace hil
