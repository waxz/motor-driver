#include "safety.h"

#include <algorithm>
#include <cmath>
#include <sstream>

namespace motorlab {

namespace {

bool velocityMode(Mode m) {
  return m == Mode::Velocity || m == Mode::VelocityDirect;
}

bool positionMode(Mode m) {
  return m == Mode::PositionProfile || m == Mode::PositionDirect;
}

double sign(double x) {
  return (x > 0.0) - (x < 0.0);
}

}  // namespace

const char* safetyStateName(SafetyState state) {
  switch (state) {
    case SafetyState::Ok: return "ok";
    case SafetyState::SoftStop: return "soft stop";
    case SafetyState::HardStop: return "hard stop";
  }
  return "?";
}

bool SafetyLimits::valid() const {
  return position_max > position_min && 2.0 * margin < position_max - position_min && max_velocity > 0.0 &&
         max_torque > 0.0 && trip_factor >= 1.0 && hard_factor >= trip_factor && stop_timeout > 0.0 &&
         stop_damping >= 0.0 && velocity_knee > 0.0 && velocity_knee <= 1.0;
}

Command SafetyGuard::stopCommand(Mode mode, const Feedback& feedback) const {
  const SafetyLimits& l = limits_;
  const double q = feedback.position, v = std::isfinite(feedback.velocity) ? feedback.velocity : 0.0;
  Command c{mode};
  if (positionMode(mode)) {
    c.position = q;  // hold here; the drive brakes with its own deceleration
    c.velocity = mode == Mode::PositionProfile ? l.max_velocity : 0.0;  // speed limit / feedforward
  } else if (mode == Mode::Torque) {
    c.torque = std::clamp(-l.damping() * v, -l.max_torque, l.max_torque);  // brake, then let go
    c.torque_limit = l.max_torque;
  } else if (mode == Mode::Impedance) {
    // Damping only (kp = 0, v* = 0), at most max_torque at this speed
    c.position = q;
    c.kd = std::abs(v) > 0.0 ? std::min(l.damping(), l.max_torque / std::abs(v)) : l.damping();
    c.torque_limit = l.max_torque;
  }
  return c;  // velocity modes: 0 rad/s
}

void SafetyGuard::trip(SafetyState state, const std::string& why, Mode mode, const Feedback& feedback, double now) {
  if (state_ == SafetyState::Ok) {
    stop_ = stopCommand(mode, feedback);
    stopped_at_ = now;
    reason_ = why;
  } else if (state == SafetyState::HardStop && state_ == SafetyState::SoftStop) {
    reason_ += "; then " + why;
  }
  state_ = std::max(state_, state);
}

void SafetyGuard::check(Mode mode, const Feedback& f, double now) {
  const SafetyLimits& l = limits_;
  const double q = f.position, v = f.velocity;
  const double outside = std::max(l.position_min - q, q - l.position_max);  // > 0 out of range
  std::ostringstream why;
  // Hard: disable at once
  if (!std::isfinite(q) || !std::isfinite(v) || !std::isfinite(f.torque)) {
    why << "feedback is not a number";
  } else if (f.timed_out) {
    why << "the drive timed out";
  } else if (std::abs(v) > l.hard_factor * l.max_velocity) {
    why << "velocity " << v << " rad/s above " << l.hard_factor * l.max_velocity;
  } else if (outside > 2.0 * l.overshoot) {
    why << "position " << q << " rad far outside [" << l.position_min << ", " << l.position_max << "]";
  } else if (state_ == SafetyState::SoftStop && std::isfinite(now) && std::isfinite(stopped_at_) &&
             now - stopped_at_ > l.stop_timeout && std::abs(v) > l.max_velocity) {
    why << "the soft stop did not slow below " << l.max_velocity << " rad/s within " << l.stop_timeout << " s";
  }
  if (!why.str().empty()) {
    trip(SafetyState::HardStop, why.str(), mode, f, now);
    return;
  }
  if (state_ != SafetyState::Ok) return;
  // Soft: stop in the mode
  if (outside > l.overshoot) {
    why << "position " << q << " rad outside [" << l.position_min << ", " << l.position_max << "]";
  } else if (std::abs(v) > l.trip_factor * l.max_velocity) {
    why << "velocity " << v << " rad/s above " << l.trip_factor * l.max_velocity;
  } else if (l.limit_torque && std::abs(f.torque) > l.trip_factor * l.max_torque) {
    why << "torque " << f.torque << " N m above " << l.trip_factor * l.max_torque;
  }
  if (!why.str().empty()) trip(SafetyState::SoftStop, why.str(), mode, f, now);
}

// A motor torque made safe at (q, v): out of the range it tapers to 0 across the margin (and
// motion out of the range is damped there), along the motion it fades from the velocity knee to 0
// at max_velocity and brakes above, within max_torque (if limit_torque)
double SafetyGuard::predicted(double v, double now) {
  if (!std::isfinite(now) || !std::isfinite(v)) return v;
  const double dt = now - last_t_;
  if (std::isfinite(last_t_) && dt > 1e-4 && dt < 0.05) {
    accel_ += 0.5 * ((v - last_v_) / dt - accel_);  // smoothed: speed feedback is noisy
  } else {
    accel_ = 0.0;
  }
  last_v_ = v;
  last_t_ = now;
  const double ahead = v + accel_ * limits_.lookahead;
  // only ever more careful: a faster speed in the same direction, never a slower one
  return ahead * v > 0.0 && std::abs(ahead) > std::abs(v) ? ahead : v;
}

double SafetyGuard::fence(double torque, double q, double v, double ahead) const {
  const SafetyLimits& l = limits_;
  const double d = l.damping();
  if (q > l.position_max - l.margin) {
    const double room = std::clamp((l.position_max - q) / l.margin, 0.0, 1.0);
    if (torque > 0.0) torque *= room;
    if (v > 0.0) torque -= d * v * (1.0 - room);
  }
  if (q < l.position_min + l.margin) {
    const double room = std::clamp((q - l.position_min) / l.margin, 0.0, 1.0);
    if (torque < 0.0) torque *= room;
    if (v < 0.0) torque -= d * v * (1.0 - room);
  }
  const double speed = std::abs(ahead), knee = l.velocity_knee * l.max_velocity;
  if (speed > knee) {
    double along = torque * sign(ahead);
    if (along > 0.0 && l.velocity_knee < 1.0) {  // the drive along the motion fades to 0 at max_velocity
      // from at most max_torque, even without the torque limit: a fraction of a huge request (a
      // stiff MIT spring far from its target) would still saturate the drive
      along = std::min(along, l.max_torque) * std::clamp((l.max_velocity - speed) / (l.max_velocity - knee), 0.0, 1.0);
    }
    const double excess = speed - l.max_velocity;
    if (excess > 0.0) along = std::min(along, -d * excess);  // above: at most braking with the excess
    torque = along * sign(ahead);
  }
  return l.limit_torque ? std::clamp(torque, -l.max_torque, l.max_torque) : torque;
}

Command SafetyGuard::apply(const Command& command, const Feedback& feedback, double now) {
  const SafetyLimits& l = limits_;
  check(command.mode, feedback, now);
  if (state_ == SafetyState::HardStop) {
    Command off{command.mode};  // zero torque in torque / impedance; the caller disables
    if (positionMode(command.mode)) off = stop_;
    return off;
  }
  if (state_ == SafetyState::SoftStop) {
    // Velocity / position stops are latched; torque / impedance damping follows the feedback
    return command.mode == Mode::Torque || command.mode == Mode::Impedance ? stopCommand(command.mode, feedback) : stop_;
  }

  const double q = feedback.position, v = feedback.velocity;
  const double ahead = predicted(v, now);
  Command c = command;
  switch (c.mode) {
    case Mode::PositionProfile:
    case Mode::PositionDirect:
      c.position = std::clamp(c.position, l.position_min, l.position_max);
      c.velocity = std::clamp(c.velocity, -l.max_velocity, l.max_velocity);
      break;
    case Mode::Velocity:
    case Mode::VelocityDirect: {
      // Speed allowed toward a range end shrinks to 0 at the end
      double v_max = l.max_velocity, v_min = -l.max_velocity;
      if (q > l.position_max - l.margin) v_max = l.max_velocity * std::max(0.0, (l.position_max - q) / l.margin);
      if (q < l.position_min + l.margin) v_min = -l.max_velocity * std::max(0.0, (q - l.position_min) / l.margin);
      c.velocity = std::clamp(c.velocity, v_min, v_max);
      break;
    }
    case Mode::Torque:
      c.torque = fence(c.torque, q, v, ahead);
      if (l.limit_torque) c.torque_limit = std::min(c.torque_limit, l.max_torque);
      break;
    case Mode::Impedance: {
      c.kp = std::max(0.0, c.kp);
      c.kd = l.limit_torque ? std::clamp(c.kd, 0.0, l.damping()) : std::max(0.0, c.kd);
      c.position = std::clamp(c.position, l.position_min, l.position_max);
      if (c.kp > 0.0 && l.limit_torque) c.position = std::clamp(c.position, q - l.max_torque / c.kp, q + l.max_torque / c.kp);
      c.velocity = std::clamp(c.velocity, -l.max_velocity, l.max_velocity);
      // The torque the drive will compute from this feedback, made safe through the feedforward
      const double spring = c.kp * (c.position - q) + c.kd * (c.velocity - v);
      c.torque = fence(spring + c.torque, q, v, ahead) - spring;
      if (l.limit_torque) c.torque_limit = std::min(c.torque_limit, l.max_torque);
      break;
    }
  }
  return c;
}

}  // namespace motorlab
