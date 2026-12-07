#include "types.h"

namespace motorlab {

namespace {
constexpr double kGravity = 9.81;
}

const char* modeName(Mode mode) {
  switch (mode) {
    case Mode::Torque: return "torque";
    case Mode::Impedance: return "impedance";
    case Mode::Velocity: return "velocity";
    case Mode::VelocityDirect: return "velocity_direct";
    case Mode::PositionProfile: return "position_profile";
    case Mode::PositionDirect: return "position_direct";
  }
  return "torque";
}

bool modeFromName(const std::string& name, Mode& mode) {
  for (Mode m : {Mode::Torque, Mode::Impedance, Mode::Velocity, Mode::VelocityDirect, Mode::PositionProfile,
                 Mode::PositionDirect}) {
    if (name == modeName(m)) {
      mode = m;
      return true;
    }
  }
  return false;
}

double Bench::inertia() const {
  return mass * length * length + arm_mass * length * length / 3.0 + extra_inertia;
}

double Bench::gravityTorque() const {
  return (mass * length + arm_mass * length / 2.0) * kGravity;
}

}  // namespace motorlab
