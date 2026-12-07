// Encoder position / velocity / acceleration estimation that rejects high-frequency noise.
//
// Offline (identification, analysis): estimateDerivatives() fits a quadratic to the positions in
// a sliding window, against the real timestamps (so loop jitter does not bias it), and reads
// position, velocity and acceleration at the window center. Zero phase: no lag.
//
// Online (control loops, live monitoring): TrackingObserver is a second-order tracking loop on
// the measured position (the "PLL" many drives use). Its bandwidth trades noise for lag; an
// acceleration feedforward (torque / inertia) removes most of the lag during accelerations.
//
//   TrackingObserver observer(50.0);           // Hz
//   observer.reset(q0);
//   every tick: observer.update(q_measured, dt, torque / inertia);
//               use observer.position(), observer.velocity()

#ifndef MOTORLAB_ALGORITHMS_ESTIMATION_H
#define MOTORLAB_ALGORITHMS_ESTIMATION_H

#include <vector>

namespace motorlab {

struct Derivatives {
  std::vector<double> position;
  std::vector<double> velocity;
  std::vector<double> acceleration;
};

// Quadratic fit over [t - half_window, t + half_window] at every sample. `q` must be continuous
// (unwrapped).
Derivatives estimateDerivatives(const std::vector<double>& t, const std::vector<double>& q, double half_window);

class TrackingObserver {
public:
  explicit TrackingObserver(double bandwidth_hz = 50.0, double damping = 1.0);

  void reset(double position, double velocity = 0.0);
  // One step with a new measurement; `acceleration` is an optional model feedforward
  void update(double measured_position, double dt, double acceleration = 0.0);

  double position() const { return position_; }
  double velocity() const { return velocity_; }
  void setBandwidth(double bandwidth_hz, double damping = 1.0);

private:
  double wn_;    // rad/s
  double zeta_;
  double position_ = 0.0;
  double velocity_ = 0.0;
};

// Online position, velocity and acceleration from encoder positions: a critically damped
// third-order (alpha-beta-gamma) tracker, stable for any bandwidth and step. Feeds online
// identification, which needs the acceleration.
class KinematicTracker {
public:
  explicit KinematicTracker(double bandwidth_hz = 30.0);

  void reset(double position, double velocity = 0.0, double acceleration = 0.0);
  void update(double measured_position, double dt);

  double position() const { return position_; }
  double velocity() const { return velocity_; }
  double acceleration() const { return acceleration_; }
  void setBandwidth(double bandwidth_hz) { wn_ = 2.0 * 3.14159265358979323846 * bandwidth_hz; }

private:
  double wn_;  // rad/s
  double position_ = 0.0;
  double velocity_ = 0.0;
  double acceleration_ = 0.0;
};

}  // namespace motorlab

#endif  // MOTORLAB_ALGORITHMS_ESTIMATION_H
