#include "drivers/damiao/damiao_can.h"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace motorlab::damiao {

namespace {

uint16_t toCode(double x, double lo, double hi, int bits) {  // linear, clamped (the SDK does not clamp)
  const double span = hi - lo;
  const double norm = std::clamp((x - lo) / span, 0.0, 1.0);
  return static_cast<uint16_t>(norm * double((1 << bits) - 1));
}

double fromCode(uint32_t code, double lo, double hi, int bits) {
  return double(code) / double((1 << bits) - 1) * (hi - lo) + lo;
}

CanFrame frame(uint32_t id) {
  CanFrame f;
  f.id = id;
  f.len = 8;
  return f;
}

void putFloat(uint8_t* p, float v) { std::memcpy(p, &v, 4); }
float getFloat(const uint8_t* p) {
  float v;
  std::memcpy(&v, p, 4);
  return v;
}

}  // namespace

CanFrame mitFrame(uint32_t id, DM_Motor_Type type, double kp, double kd, double q, double dq, double tau) {
  const Limit_param lim = limitParam(type);
  const uint16_t kp_u = toCode(kp, 0, 500, 12), kd_u = toCode(kd, 0, 5, 12);
  const uint16_t q_u = toCode(q, -lim.Q_MAX, lim.Q_MAX, 16);
  const uint16_t dq_u = toCode(dq, -lim.DQ_MAX, lim.DQ_MAX, 12);
  const uint16_t tau_u = toCode(tau, -lim.TAU_MAX, lim.TAU_MAX, 12);
  CanFrame f = frame(id);
  f.data = {uint8_t(q_u >> 8), uint8_t(q_u & 0xFF), uint8_t(dq_u >> 4), uint8_t(((dq_u & 0xF) << 4) | ((kp_u >> 8) & 0xF)),
            uint8_t(kp_u & 0xFF), uint8_t(kd_u >> 4), uint8_t(((kd_u & 0xF) << 4) | ((tau_u >> 8) & 0xF)), uint8_t(tau_u & 0xFF)};
  return f;
}

CanFrame posVelFrame(uint32_t id, double position, double velocity) {
  CanFrame f = frame(id + 0x100);
  putFloat(f.data.data(), float(position));
  putFloat(f.data.data() + 4, float(velocity));
  return f;
}

CanFrame velFrame(uint32_t id, double velocity) {
  CanFrame f = frame(id + 0x200);
  putFloat(f.data.data(), float(velocity));
  return f;
}

CanFrame posForceFrame(uint32_t id, double position, uint16_t speed_raw, uint16_t torque_raw) {
  CanFrame f = frame(id + 0x300);
  putFloat(f.data.data(), float(position));
  std::memcpy(f.data.data() + 4, &speed_raw, 2);
  std::memcpy(f.data.data() + 6, &torque_raw, 2);
  return f;
}

CanFrame posVelCspFrame(uint32_t id, double position, double velocity) {
  CanFrame f = frame(id + 0x400);
  putFloat(f.data.data(), float(position));
  putFloat(f.data.data() + 4, float(velocity));
  return f;
}

CanFrame velCspFrame(uint32_t id, double velocity) {
  CanFrame f = frame(id + 0x500);
  putFloat(f.data.data(), float(velocity));
  return f;
}

CanFrame torCspFrame(uint32_t id, double torque) {
  CanFrame f = frame(id + 0x600);
  putFloat(f.data.data(), float(torque));
  return f;
}

CanFrame specialFrame(uint32_t id, Special command) {
  CanFrame f = frame(id);
  f.data = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, uint8_t(command)};
  return f;
}

CanFrame refreshFrame(uint32_t id) {
  CanFrame f = frame(kRegisterId);
  f.data = {uint8_t(id & 0xFF), uint8_t((id >> 8) & 0xFF), 0xCC, 0, 0, 0, 0, 0};
  return f;
}

CanFrame readRegisterFrame(uint32_t id, uint8_t rid) {
  CanFrame f = frame(kRegisterId);
  f.data = {uint8_t(id & 0xFF), uint8_t((id >> 8) & 0xFF), 0x33, rid, 0, 0, 0, 0};
  return f;
}

CanFrame writeRegisterFrame(uint32_t id, uint8_t rid, uint32_t raw) {
  CanFrame f = frame(kRegisterId);
  f.data = {uint8_t(id & 0xFF), uint8_t((id >> 8) & 0xFF), 0x55, rid, uint8_t(raw & 0xFF), uint8_t((raw >> 8) & 0xFF),
            uint8_t((raw >> 16) & 0xFF), uint8_t((raw >> 24) & 0xFF)};
  return f;
}

CanFrame saveRegistersFrame(uint32_t id) {
  CanFrame f = frame(kRegisterId);
  f.data = {uint8_t(id & 0xFF), uint8_t((id >> 8) & 0xFF), 0xAA, 0x01, 0, 0, 0, 0};
  return f;
}

CanFrame commandFrame(uint32_t id, DM_Motor_Type type, Control_Mode mode, const Command& c) {
  switch (mode) {
    case MIT_MODE:
      if (c.mode == Mode::Torque) return mitFrame(id, type, 0, 0, 0, 0, c.torque);
      return mitFrame(id, type, c.kp, c.kd, c.position, c.velocity, c.torque);
    case POS_VEL_MODE:
      return posVelFrame(id, c.position, std::abs(c.velocity));
    case VEL_MODE:
      return velFrame(id, c.velocity);
    case POS_FORCE_MODE: {
      const double tau_max = limitParam(type).TAU_MAX;
      return posForceFrame(id, c.position, uint16_t(std::min(10000.0, std::abs(c.velocity) * 100.0)),
                           uint16_t(std::clamp(c.torque_limit / tau_max, 0.0, 1.0) * 10000.0));
    }
    case POS_VEL_CSP_MODE:
      return posVelCspFrame(id, c.position, c.velocity);
    case VEL_CSP_MODE:
      return velCspFrame(id, c.velocity);
    case TORQUE_CSP_MODE:
      return torCspFrame(id, c.torque);
  }
  return mitFrame(id, type, 0, 0, 0, 0, 0);
}

bool registerIsInteger(uint8_t rid) {
  return (7 <= rid && rid <= 10) || (13 <= rid && rid <= 16) || (35 <= rid && rid <= 36);
}

uint32_t registerRaw(uint8_t rid, double value) {
  if (registerIsInteger(rid)) return static_cast<uint32_t>(std::llround(value));
  float f = static_cast<float>(value);
  uint32_t raw;
  std::memcpy(&raw, &f, 4);
  return raw;
}

double registerValue(uint8_t rid, uint32_t raw) {
  if (registerIsInteger(rid)) return double(raw);
  float f;
  std::memcpy(&f, &raw, 4);
  return double(f);
}

Reply parseReply(const CanFrame& f, DM_Motor_Type type) {
  Reply r;
  const auto& d = f.data;
  if (d[2] == 0x33 || d[2] == 0x55 || d[2] == 0xAA) {  // register answer / write echo / save echo: id low, id high, 33|55|AA, rid, value
    // (a feedback frame could carry these bytes too: register replies come from the master id with
    // the motor id spelled out in bytes 0-1; accept when the rid is a known register number)
    const uint8_t rid = d[3];
    if (rid <= 81 && f.len == 8 && (d[1] == 0x00 || d[1] == 0x01)) {
      r.kind = Reply::RegisterReply;
      r.motor = uint32_t(d[0]) | (uint32_t(d[1]) << 8);
      r.rid = rid;
      r.raw = uint32_t(d[4]) | (uint32_t(d[5]) << 8) | (uint32_t(d[6]) << 16) | (uint32_t(d[7]) << 24);
      r.write = d[2] == 0x55;
      return r;
    }
  }
  const Limit_param lim = limitParam(type);
  r.kind = Reply::FeedbackReply;
  r.motor = d[0] & 0x0F;
  const int err = (d[0] >> 4) & 0x0F;
  Feedback fb;
  fb.position = fromCode((uint32_t(d[1]) << 8) | d[2], -lim.Q_MAX, lim.Q_MAX, 16);
  fb.velocity = fromCode((uint32_t(d[3]) << 4) | (d[4] >> 4), -lim.DQ_MAX, lim.DQ_MAX, 12);
  fb.torque = fromCode((uint32_t(d[4] & 0xF) << 8) | d[5], -lim.TAU_MAX, lim.TAU_MAX, 12);
  fb.enabled = err == ERR_ENABLED;
  fb.timed_out = err == ERR_COMM_LOST;
  fb.error = err;
  fb.temperature_mos = d[6];
  fb.temperature_rotor = d[7];
  fb.time = f.time;
  r.feedback = unbiasedFeedback(fb, type);  // codes are truncations: the value is mid-step
  r.feedback.temperature_mos = d[6], r.feedback.temperature_rotor = d[7], r.feedback.time = f.time;
  return r;
}

CanFrame feedbackFrame(uint32_t reply_id, uint32_t motor_id, DM_Motor_Type type, const Feedback& fb) {
  const Limit_param lim = limitParam(type);
  const uint16_t q = toCode(fb.position, -lim.Q_MAX, lim.Q_MAX, 16);
  const uint16_t dq = toCode(fb.velocity, -lim.DQ_MAX, lim.DQ_MAX, 12);
  const uint16_t tau = toCode(fb.torque, -lim.TAU_MAX, lim.TAU_MAX, 12);
  const int err = fb.timed_out ? ERR_COMM_LOST : (fb.enabled ? ERR_ENABLED : ERR_DISABLED);
  CanFrame f = frame(reply_id);
  const auto temp = [](double t) { return uint8_t(std::isfinite(t) ? std::clamp(t, 0.0, 255.0) : 30.0); };
  f.data = {uint8_t((err << 4) | (motor_id & 0x0F)), uint8_t(q >> 8), uint8_t(q & 0xFF), uint8_t(dq >> 4),
            uint8_t(((dq & 0xF) << 4) | ((tau >> 8) & 0xF)), uint8_t(tau & 0xFF), temp(fb.temperature_mos),
            temp(fb.temperature_rotor)};
  return f;
}

Request decodeRequest(const CanFrame& f, DM_Motor_Type type) {
  Request r;
  const auto& d = f.data;
  if (f.id == kRegisterId) {
    r.motor = uint32_t(d[0]) | (uint32_t(d[1]) << 8);
    r.rid = d[3];
    switch (d[2]) {
      case 0xCC: r.kind = Request::RefreshRequest; break;
      case 0x33: r.kind = Request::ReadRegister; break;
      case 0x55:
        r.kind = Request::WriteRegister;
        r.raw = uint32_t(d[4]) | (uint32_t(d[5]) << 8) | (uint32_t(d[6]) << 16) | (uint32_t(d[7]) << 24);
        break;
      case 0xAA: r.kind = Request::SaveRegisters; break;
      default: break;
    }
    return r;
  }
  const uint32_t base = f.id & 0xF00;
  r.motor = f.id & 0xFF;
  bool special = base == 0 && d[7] >= 0xFB && d[7] <= 0xFE;
  for (int i = 0; i < 7; ++i) special = special && d[i] == 0xFF;
  if (special) {
    r.kind = Request::SpecialRequest;
    r.special = Special(d[7]);
    return r;
  }
  r.kind = Request::CommandRequest;
  Command& c = r.command;
  switch (base) {
    case 0x000: {
      const Limit_param lim = limitParam(type);
      const uint32_t q = (uint32_t(d[0]) << 8) | d[1];
      const uint32_t dq = (uint32_t(d[2]) << 4) | (d[3] >> 4);
      const uint32_t kp = (uint32_t(d[3] & 0xF) << 8) | d[4];
      const uint32_t kd = (uint32_t(d[5]) << 4) | (d[6] >> 4);
      const uint32_t tau = (uint32_t(d[6] & 0xF) << 8) | d[7];
      r.mode = MIT_MODE;
      c.kp = fromCode(kp, 0, 500, 12);
      c.kd = fromCode(kd, 0, 5, 12);
      c.position = fromCode(q, -lim.Q_MAX, lim.Q_MAX, 16);
      c.velocity = fromCode(dq, -lim.DQ_MAX, lim.DQ_MAX, 12);
      c.torque = fromCode(tau, -lim.TAU_MAX, lim.TAU_MAX, 12);
      c.mode = (kp == 0 && kd == 0) ? Mode::Torque : Mode::Impedance;
      break;
    }
    case 0x100:
      r.mode = POS_VEL_MODE;
      c.mode = genericMode(r.mode);
      c.position = getFloat(&d[0]);
      c.velocity = getFloat(&d[4]);
      break;
    case 0x200:
      r.mode = VEL_MODE;
      c.mode = genericMode(r.mode);
      c.velocity = getFloat(&d[0]);
      break;
    case 0x300: {
      r.mode = POS_FORCE_MODE;
      c.mode = Mode::PositionProfile;
      uint16_t speed, torque;
      std::memcpy(&speed, &d[4], 2);
      std::memcpy(&torque, &d[6], 2);
      c.position = getFloat(&d[0]);
      c.velocity = posForceSpeed(speed);
      c.torque_limit = posForceTorque(torque, limitParam(type).TAU_MAX);
      break;
    }
    case 0x400:
      r.mode = POS_VEL_CSP_MODE;
      c.mode = genericMode(r.mode);
      c.position = getFloat(&d[0]);
      c.velocity = getFloat(&d[4]);
      break;
    case 0x500:
      r.mode = VEL_CSP_MODE;
      c.mode = genericMode(r.mode);
      c.velocity = getFloat(&d[0]);
      break;
    case 0x600:
      r.mode = TORQUE_CSP_MODE;
      c.mode = Mode::Torque;
      c.torque = getFloat(&d[0]);
      break;
    default:
      r.kind = Request::Unknown;
  }
  return r;
}

CanFrame registerReplyFrame(uint32_t reply_id, uint32_t motor_id, uint8_t rid, uint32_t raw, bool write) {
  CanFrame f = frame(reply_id);
  f.data = {uint8_t(motor_id & 0xFF), uint8_t((motor_id >> 8) & 0xFF), uint8_t(write ? 0x55 : 0x33), rid,
            uint8_t(raw & 0xFF),      uint8_t((raw >> 8) & 0xFF),      uint8_t((raw >> 16) & 0xFF), uint8_t((raw >> 24) & 0xFF)};
  return f;
}

}  // namespace motorlab::damiao
