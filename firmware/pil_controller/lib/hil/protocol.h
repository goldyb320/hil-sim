// Serial message layouts: MUST match src/hil_sim/io/serial_link.py exactly.
//
//   SENSOR   plant -> board   type 0x01, seq u32, t_s, omega, i_a, v_bus (f32)   21 bytes
//   COMMAND  board -> plant   type 0x02, seq u32, v_cmd, setpoint, kp, ki (f32),
//                             status u8                                       22 bytes
//   PARAMS   plant -> board   type 0x03, setpoint, kp, ki (f32)                13 bytes
//
// All little-endian (the ESP32 and every PC are little-endian), no padding.
// Packing is done field by field with memcpy at fixed offsets, never by
// casting the byte buffer to a struct: that avoids padding and alignment
// surprises, which is the classic bug when two machines share a struct.
#pragma once

#include <stddef.h>
#include <stdint.h>

namespace hil {

constexpr uint8_t kMsgSensor = 0x01;
constexpr uint8_t kMsgCommand = 0x02;
constexpr uint8_t kMsgParams = 0x03;

constexpr size_t kSensorSize = 21;
constexpr size_t kCommandSize = 22;
constexpr size_t kParamsSize = 13;

constexpr uint8_t kStatusSensorFault = 0x01;  // plausibility check latched

struct SensorMsg {
  uint32_t seq;
  float t_s;
  float omega;
  float i_a;
  float v_bus;
};

struct CommandMsg {
  uint32_t seq;
  float v_cmd;
  float setpoint;
  float kp;
  float ki;
  uint8_t status;
};

struct ParamsMsg {
  float setpoint;
  float kp;
  float ki;
};

// Return false if the payload has the wrong type byte or length.
bool unpack_sensor(const uint8_t* p, size_t len, SensorMsg* out);
bool unpack_params(const uint8_t* p, size_t len, ParamsMsg* out);
// Writes exactly kCommandSize bytes into out.
void pack_command(const CommandMsg& m, uint8_t* out);
// The other direction too, so the tests can play the plant's side.
void pack_sensor(const SensorMsg& m, uint8_t* out);

}  // namespace hil
