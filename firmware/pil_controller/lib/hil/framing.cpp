#include "framing.h"

#include <string.h>

//PORTING OVER PYTHON FUNCTIONS FROM src/hil_sim/io/framing.py

namespace hil {

uint16_t crc16_ccitt(const uint8_t* data, size_t len) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < len; i++)
  {
    crc ^= static_cast<uint16_t>(data[i]) << 8;
    for(int j = 0; j < 8; j++)
    {
      if(crc & 0x8000)
      {
        crc = (crc << 1) ^ 0x1021;
      }else
      {
        crc <<= 1;
      }
    }
  }
  return crc;
}

size_t cobs_encode(const uint8_t* in, size_t len, uint8_t* out, size_t out_cap) {

  if (out_cap == 0) return 0;

  size_t n = 1;
  size_t code_index = 0;
  size_t code = 0x01;

  for (size_t i = 0; i < len; i++)
  {
    if (in[i] == 0)
    {
      out[code_index] = code;
      if (n >= out_cap) return 0;
      code_index = n++;
      code = 0x01;
    }else
    {
      if (n >= out_cap) return 0;
      out[n++] = in[i];
      code++;
      if (code == 0xFF)
      {
        out[code_index] = code;
        if (n >= out_cap) return 0;
        code_index = n++;
        code = 0x01;
      }
    }
  }
  out[code_index] = code;
  return n;
}

bool cobs_decode(const uint8_t* in, size_t len, uint8_t* out, size_t out_cap, size_t* out_len) {
  size_t read_index = 0;
  size_t write_index = 0;
  while (read_index < len)
  {
    uint8_t code = in[read_index];
    if (code == 0 || read_index + code > len)
    {
      return false;
    }
    read_index++;
    for (size_t i = 0; i < static_cast<size_t>(code - 1); i++)
    {
      if (in[read_index] == 0)
      {
        return false;
      }
      if (write_index >= out_cap)
      {
        return false;
      }
      out[write_index++] = in[read_index++];
    }
    if (code < 0xFF && read_index < len)
    {
      if (write_index >= out_cap)
      {
        return false;
      }
      out[write_index++] = 0;
    }
  }
  *out_len = write_index;
  return true;
}

size_t encode_frame(const uint8_t* payload, size_t len, uint8_t* out, size_t out_cap) {
  if (len > kMaxPayload) return 0;
  uint8_t body[kMaxPayload + 2];
  memcpy(body, payload, len);
  const uint16_t crc = crc16_ccitt(payload, len);
  body[len] = static_cast<uint8_t>(crc & 0xFF);  // little-endian, like Python's "<H"
  body[len + 1] = static_cast<uint8_t>(crc >> 8);
  if (out_cap < 1) return 0;
  const size_t n = cobs_encode(body, len + 2, out, out_cap - 1);  // leave room for 0x00
  if (n == 0) return 0;
  out[n] = 0x00;
  return n + 1;
}

bool FrameReader::push(uint8_t b) {
  if (b != 0x00) {
    if (overflowed_) return false;
    if (len_ >= kBufSize) {  // runaway frame: drop it, resync at the next 0x00
      overflowed_ = true;
      len_ = 0;
      return false;
    }
    buf_[len_++] = b;
    return false;
  }

  // Delimiter: try to turn what we collected into a payload.
  const size_t frame_len = len_;
  const bool overflowed = overflowed_;
  len_ = 0;
  overflowed_ = false;
  if (overflowed) {
    ++bad_;
    return false;
  }
  if (frame_len == 0) return false;  // idle 0x00s between frames are fine

  size_t body_len = 0;
  if (!cobs_decode(buf_, frame_len, payload_, sizeof(payload_), &body_len) || body_len < 2) {
    ++bad_;
    return false;
  }
  const size_t n = body_len - 2;
  const uint16_t got = static_cast<uint16_t>(payload_[n] | (payload_[n + 1] << 8));
  if (crc16_ccitt(payload_, n) != got) {
    ++bad_;
    return false;
  }
  payload_len_ = n;
  ++good_;
  return true;
}

}  // namespace hil
