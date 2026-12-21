#include "protocol.h"

#include <string.h>

namespace hil {

namespace {
template <typename T>
T get(const uint8_t* p, size_t offset) {
  T v;
  memcpy(&v, p + offset, sizeof(T));
  return v;
}
template <typename T>
void put(uint8_t* p, size_t offset, T v) {
  memcpy(p + offset, &v, sizeof(T));
}
}  // namespace

bool unpack_sensor(const uint8_t* p, size_t len, SensorMsg* out) {
  if (len != kSensorSize || p[0] != kMsgSensor) return false;
  out->seq = get<uint32_t>(p, 1);
  out->t_s = get<float>(p, 5);
  out->omega = get<float>(p, 9);
  out->i_a = get<float>(p, 13);
  out->v_bus = get<float>(p, 17);
  return true;
}

bool unpack_params(const uint8_t* p, size_t len, ParamsMsg* out) {
  if (len != kParamsSize || p[0] != kMsgParams) return false;
  out->setpoint = get<float>(p, 1);
  out->kp = get<float>(p, 5);
  out->ki = get<float>(p, 9);
  return true;
}

void pack_command(const CommandMsg& m, uint8_t* out) {
  out[0] = kMsgCommand;
  put(out, 1, m.seq);
  put(out, 5, m.v_cmd);
  put(out, 9, m.setpoint);
  put(out, 13, m.kp);
  put(out, 17, m.ki);
  out[21] = m.status;
}

void pack_sensor(const SensorMsg& m, uint8_t* out) {
  out[0] = kMsgSensor;
  put(out, 1, m.seq);
  put(out, 5, m.t_s);
  put(out, 9, m.omega);
  put(out, 13, m.i_a);
  put(out, 17, m.v_bus);
}

}  // namespace hil
