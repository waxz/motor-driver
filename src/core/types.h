// Vendor-neutral actuator vocabulary shared by drivers, algorithms, simulation and tools.
// No simulation and no hardware code here.

#ifndef MOTORLAB_CORE_TYPES_H
#define MOTORLAB_CORE_TYPES_H

#include <limits>
#include <string>

namespace motorlab {

// Control modes servo drives usually offer; vendors map theirs onto these
// (e.g. Damiao MIT -> Impedance, POS_VEL -> PositionProfile)
enum class Mode {
  Torque,          // torque
  Impedance,       // kp (position - q) + kd (velocity - v) + torque  (a.k.a. MIT mode)
  Velocity,        // velocity reached with acceleration ramps
  VelocityDirect,  // velocity setpoint streamed every cycle
  PositionProfile, // trapezoidal move to position at up to `velocity`, torque <= torque_limit
  PositionDirect,  // position setpoint streamed every cycle, `velocity` as feedforward
};
const char* modeName(Mode mode);
bool modeFromName(const std::string& name, Mode& mode);

struct Command {
  Mode mode = Mode::Torque;
  double position = 0.0;  // rad
  double velocity = 0.0;  // rad/s
  double torque = 0.0;    // N m
  double kp = 0.0;        // N m/rad (Impedance)
  double kd = 0.0;        // N m s/rad (Impedance)
  double torque_limit = std::numeric_limits<double>::infinity();  // N m
};

// What a drive reports (output side, SI)
struct Feedback {
  double position = 0.0;
  double velocity = 0.0;
  double torque = 0.0;  // drive torque as reported (from the current), friction not included
  bool enabled = false;
  bool timed_out = false;  // the drive disabled itself after missing commands
  int error = 0;           // vendor error / state code, 0 if none
  bool rejected = false;   // the command was not sent: the drive did not take its mode
  bool stale = false;      // no reply came: the values are the last known ones
  double temperature_mos = std::numeric_limits<double>::quiet_NaN();    // deg C, the drive's power stage
  double temperature_rotor = std::numeric_limits<double>::quiet_NaN();  // deg C, the motor winding
  double time = std::numeric_limits<double>::quiet_NaN();               // s, when the reply arrived (driver clock)
};

// A known load for experiments: an arm with an added mass (BAM-style pendulum), q = 0 hanging
struct Bench {
  double mass = 0.0;           // kg, added at the end of the arm
  double length = 0.0;         // m, axis to the added mass
  double arm_mass = 0.0;       // kg, the arm itself (uniform bar of `length`)
  double extra_inertia = 0.0;  // kg m^2, anything else on the shaft

  static Bench pendulum(double mass, double length, double arm_mass = 0.0) { return {mass, length, arm_mass, 0.0}; }
  double inertia() const;        // kg m^2 about the axis
  double gravityTorque() const;  // N m: gravity torque = -gravityTorque() sin(q)
};

}  // namespace motorlab

#endif  // MOTORLAB_CORE_TYPES_H
