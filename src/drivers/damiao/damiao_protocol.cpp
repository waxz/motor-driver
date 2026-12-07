#include "damiao_protocol.h"

#include <cmath>

namespace motorlab::damiao {

namespace {

constexpr Limit_param kLimits[Num_Of_Motor] = {
  {12.5f, 30.0f, 10.0f},    // DM4310
  {12.5f, 50.0f, 10.0f},    // DM4310_48V
  {12.5f, 8.0f, 28.0f},     // DM4340
  {12.5f, 10.0f, 28.0f},    // DM4340_48V
  {12.5f, 45.0f, 20.0f},    // DM6006
  {12.566f, 20.0f, 120.0f}, // DM6248P
  {12.5f, 45.0f, 40.0f},    // DM8006
  {12.5f, 45.0f, 54.0f},    // DM8009
  {12.5f, 25.0f, 200.0f},   // DM10010L
  {12.5f, 20.0f, 200.0f},   // DM10010
  {12.5f, 280.0f, 1.0f},    // DMH3510
  {12.5f, 45.0f, 10.0f},    // DMH6215
  {12.5f, 45.0f, 10.0f},    // DMG6220
  {12.5f, 10.0f, 12.0f},    // DMJH11
};

constexpr const char* kNames[Num_Of_Motor] = {
  "DM4310", "DM4310_48V", "DM4340", "DM4340_48V", "DM6006", "DM6248P", "DM8006",
  "DM8009", "DM10010L", "DM10010", "DMH3510", "DMH6215", "DMG6220", "DMJH11",
};

}  // namespace

Limit_param limitParam(DM_Motor_Type type) {
  return kLimits[type];
}

const char* motorTypeName(DM_Motor_Type type) {
  return type < Num_Of_Motor ? kNames[type] : "unknown";
}

bool motorTypeFromName(const std::string& name, DM_Motor_Type& type) {
  for (int i = 0; i < Num_Of_Motor; ++i) {
    if (name == kNames[i]) {
      type = static_cast<DM_Motor_Type>(i);
      return true;
    }
  }
  return false;
}

Feedback unbiasedFeedback(const Feedback& f, DM_Motor_Type type) {
  const Limit_param lim = kLimits[type];
  Feedback out = f;
  out.position += lim.Q_MAX / 65535.0;    // half of 2 Q_MAX / (2^16 - 1)
  out.velocity += lim.DQ_MAX / 4095.0;    // half of 2 DQ_MAX / (2^12 - 1)
  out.torque += lim.TAU_MAX / 4095.0;
  return out;
}

Control_Mode dmMode(const Command& c) {
  switch (c.mode) {
      // for DM-J4310-2EC V1.1, only MIT, VEL_MODE, POS_VEL_MODE

    case Mode::Torque: return MIT_MODE;
    case Mode::Impedance: return MIT_MODE;
    case Mode::Velocity: return VEL_MODE;
    case Mode::VelocityDirect: return VEL_CSP_MODE;
    case Mode::PositionProfile: return POS_VEL_MODE;
    // case Mode::PositionProfile: return std::isfinite(c.torque_limit) ? POS_FORCE_MODE : POS_VEL_MODE;
    case Mode::PositionDirect: return POS_VEL_CSP_MODE;
  }
  return MIT_MODE;
}

Mode genericMode(Control_Mode mode) {
  switch (mode) {
    case MIT_MODE: return Mode::Impedance;
    case POS_VEL_MODE: return Mode::PositionProfile;
    case VEL_MODE: return Mode::Velocity;
    case POS_FORCE_MODE: return Mode::PositionProfile;
    case POS_VEL_CSP_MODE: return Mode::PositionDirect;
    case VEL_CSP_MODE: return Mode::VelocityDirect;
    case TORQUE_CSP_MODE: return Mode::Torque;
  }
  return Mode::Impedance;
}

}  // namespace motorlab::damiao
