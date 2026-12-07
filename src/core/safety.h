// Safety envelope for a motor: position range, speed and torque limits, and an emergency stop.
//
// SafetyGuard sits between a controller and the driver every tick:
//   Command safe = guard.apply(command, feedback, driver.now());
//   if (guard.hardStop()) driver.disable(motor);   // the guard cannot disable: the caller must
//   else driver.send(motor, safe);                 // the command made safe, or the soft stop
//
// The guard never changes the drive's mode (a mode switch can fail on the drive): commands and
// the soft stop stay in the mode of the command.
//
// Shaping, while ok:
// - Velocity modes: speed clamped to max_velocity, tapered to 0 toward a range end inside the
//   last `margin` of the range.
// - Position modes: target clamped into the range, speed clamped to max_velocity.
// - Torque mode: torque clamped to max_torque; inside the margin the torque pushing out of the
//   range tapers to 0 at the end; the velocity guard: from velocity_knee x max_velocity the torque
//   along the motion fades, reaching 0 at max_velocity, and above it is replaced by braking
//   (stop_damping times the excess speed). The guard acts once per command on feedback that is
//   already old, while the drive keeps applying the torque (and in MIT its spring) in between: it
//   judges the speed `lookahead` s ahead, from the acceleration of the last feedbacks (when apply()
//   gets the time), so a light load under a large torque stops accelerating before the limit.
// - Impedance (MIT): kp >= 0, kd in [0, stop_damping], target clamped into the range and to where
//   the spring alone stays within max_torque, target speed to max_velocity, and the feedforward
//   adjusted so the torque the drive will compute from this feedback stays within max_torque (and
//   gets the same range fence and velocity guard as torque mode). torque_limit is set for drives
//   that honor it.
// - limit_torque false (no torque limit): no torque clamp, no torque trip, no MIT target / kd
//   clamps; the position fence, the velocity guard and the speed / position stops stay, and the
//   drive's own current limit. max_torque then only sets the braking (stop_damping's default).
//   Only when nothing can be hit inside the position range and the load can take the motor's full
//   torque: the guard no longer bounds the force of an impact, only the speed it happens at.
//
// Emergency stop, checked on every feedback:
// - Soft stop, latched: the position leaves the range by more than `overshoot`, the speed exceeds
//   trip_factor * max_velocity, or the torque trip_factor * max_torque. The motor is stopped in its
//   mode: 0 rad/s (velocity), hold the position (position), damping only, -stop_damping * v
//   (torque, impedance with kp = 0, v* = 0). apply() keeps returning the stop.
// - Hard stop, latched: the speed exceeds hard_factor * max_velocity, the position leaves the
//   range by more than 2 * overshoot, the feedback is not a number or the drive timed out, or a
//   soft stop has not brought the speed under max_velocity within stop_timeout. The caller must
//   disable the drive (torque off): hardStop() is true and apply() returns zero torque.

#ifndef MOTORLAB_CORE_SAFETY_H
#define MOTORLAB_CORE_SAFETY_H

#include "types.h"

#include <limits>
#include <string>

namespace motorlab {

struct SafetyLimits {
  double position_min = -1.0;  // rad
  double position_max = 1.0;   // rad
  double max_velocity = 2.0;   // rad/s
  double max_torque = 1.0;     // N m
  double margin = 0.15;        // rad: zone at each end of the range where motion out tapers to 0
  double overshoot = 0.1;      // rad beyond the range before a soft stop (twice: hard stop)
  double trip_factor = 1.5;    // speed / torque above trip_factor * limit: soft stop
  double hard_factor = 2.0;    // speed above hard_factor * max_velocity: hard stop (disable)
  double stop_timeout = 0.5;   // s for a soft stop to get under max_velocity, else hard stop
  double stop_damping = 0.0;   // N m s/rad braking in torque / impedance; 0 = max_torque / max_velocity
  double velocity_knee = 0.8;  // torque / impedance: drive along the motion fades from this x max_velocity
  double lookahead = 0.005;    // s: the velocity guard acts on the speed predicted this far ahead
  bool limit_torque = true;    // false: no torque clamp or trip (see above)

  bool valid() const;
  double center() const { return 0.5 * (position_min + position_max); }
  double halfRange() const { return 0.5 * (position_max - position_min); }
  double damping() const { return stop_damping > 0.0 ? stop_damping : max_torque / max_velocity; }
};

enum class SafetyState { Ok, SoftStop, HardStop };
const char* safetyStateName(SafetyState state);

class SafetyGuard {
public:
  explicit SafetyGuard(const SafetyLimits& limits) : limits_(limits) {}

  const SafetyLimits& limits() const { return limits_; }
  // Checks the feedback (latching a stop on a violation) and returns the command made safe, or
  // the stop once stopped. `now` (s, any clock) times the soft stop; without it a soft stop only
  // escalates on hard_factor.
  Command apply(const Command& command, const Feedback& feedback,
                double now = std::numeric_limits<double>::quiet_NaN());
  SafetyState state() const { return state_; }
  bool ok() const { return state_ == SafetyState::Ok; }
  bool hardStop() const { return state_ == SafetyState::HardStop; }
  const std::string& reason() const { return reason_; }

  // Stopping in `mode` from this feedback: 0 rad/s, hold the position, or damping only
  Command stopCommand(Mode mode, const Feedback& feedback) const;
  // The torque limit on or off while running (see limit_torque)
  void setLimitTorque(bool on) { limits_.limit_torque = on; }

private:
  void check(Mode mode, const Feedback& feedback, double now);
  void trip(SafetyState state, const std::string& why, Mode mode, const Feedback& feedback, double now);
  // `v` the measured speed (range fence), `ahead` the predicted one (velocity guard)
  double fence(double torque, double q, double v, double ahead) const;
  double predicted(double v, double now);  // the speed lookahead s ahead (v without a time)

  SafetyLimits limits_;
  SafetyState state_ = SafetyState::Ok;
  std::string reason_;
  Command stop_;            // the latched soft stop (velocity, position modes)
  double stopped_at_ = 0.0; // when the soft stop latched (NaN: unknown)
  double last_v_ = 0.0, last_t_ = std::numeric_limits<double>::quiet_NaN(), accel_ = 0.0;  // lookahead
};

}  // namespace motorlab

#endif  // MOTORLAB_CORE_SAFETY_H
