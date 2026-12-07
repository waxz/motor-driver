// Real-time identification of the load and friction an actuator sees, sample by sample.
//
// Recursive least squares with forgetting on the reported torque:
//   tau = J a + Gs sin(q) + Gc cos(q) + coulomb sign(v) + viscous v + bias
// J: total inertia at the output (rotor + load); Gs, Gc: gravity of the load, any zero offset
// (amplitude hypot(Gs, Gc), phase atan2(Gc, Gs)); coulomb, viscous: friction; bias: torque sensor
// offset. Units follow the reported torque (a torque constant error scales them all).
//
//   TrackingObserver observer(30.0);                // algorithms/estimation.h
//   OnlineDynamicsEstimator estimator;
//   every tick: observer.update(q_measured, dt);
//               estimator.update(observer.position(), observer.velocity(), tau, dt);
//               estimator.estimate() / predictTorque(...) for compensation
//
// update() uses filtered regression: the torque and every regressor go through the same
// low-pass filter (filter_bandwidth), and the filtered acceleration comes from the filter state,
// a_f = w (v - v_f), not from differentiating twice. A noisy acceleration regressor biases
// least squares toward zero (errors in variables); this avoids it. updateWithAcceleration() takes
// your own acceleration instead.
//
// O(n^2) per sample (n <= 6), no allocation: suitable for the control loop. Samples at rest are
// skipped (the friction direction is undefined there). The covariance is bounded so it does not
// blow up while the motion is poor. Excite with several frequencies at once: at a single
// frequency a pendulum's acceleration is proportional to sin(q) and inertia and gravity mix.

#ifndef MOTORLAB_ALGORITHMS_ONLINE_IDENTIFICATION_H
#define MOTORLAB_ALGORITHMS_ONLINE_IDENTIFICATION_H

#include <Eigen/Core>

namespace motorlab {

class OnlineDynamicsEstimator {
public:
  struct Options {
    double forgetting = 0.9995;        // per sample: memory ~ 1/(1 - forgetting) samples
    double initial_covariance = 1e3;
    double max_covariance_trace = 1e6;
    double min_speed = 0.03;           // rad/s, samples slower than this are skipped
    double sign_smoothing = 0.01;      // rad/s, sign(v) ~ tanh(v / sign_smoothing)
    double filter_bandwidth = 2.0;     // Hz, the shared low-pass of update()
    bool inertia = true;               // which terms to estimate
    bool gravity = true;
    bool coulomb = true;
    bool viscous = true;
    bool bias = true;
  };

  struct Estimate {
    double inertia = 0.0;            // kg m^2
    double gravity_amplitude = 0.0;  // N m
    double gravity_phase = 0.0;      // rad: gravity term = amplitude sin(q + phase)
    double coulomb = 0.0;            // N m
    double viscous = 0.0;            // N m s/rad
    double bias = 0.0;               // N m
    double residual_rms = 0.0;       // N m, recent prediction error
    long samples = 0;                // samples used
  };

  OnlineDynamicsEstimator() : OnlineDynamicsEstimator(Options{}) {}
  explicit OnlineDynamicsEstimator(const Options& options);

  void reset();
  // One sample every tick: position, velocity (e.g. from TrackingObserver), reported torque and
  // the time since the previous sample. Filtered regression. Returns false if skipped.
  bool update(double q, double v, double torque, double dt);
  // One sample with your own acceleration (e.g. KinematicTracker), no filtering
  bool updateWithAcceleration(double q, double v, double a, double torque);

  Estimate estimate() const;
  double predictTorque(double q, double v, double a) const;  // the full model
  double gravityTorque(double q) const;
  double frictionTorque(double v) const;                     // torque the drive spends on friction (signed like v)

private:
  static constexpr int kTerms = 6;  // a, sin q, cos q, sign v, v, 1
  using Vector = Eigen::Matrix<double, kTerms, 1>;
  using Matrix = Eigen::Matrix<double, kTerms, kTerms>;

  Vector regressor(double q, double v, double a) const;
  bool rls(const Vector& phi, double torque);

  Options options_;
  // update(): low-pass states of the regressors (index 0 holds the filtered velocity) and torque
  Vector filtered_;
  double filtered_torque_ = 0.0;
  bool filter_started_ = false;
  Vector mask_;   // 1 for estimated terms
  Vector theta_;
  Matrix p_;
  double residual_square_ = 0.0;
  long samples_ = 0;
};

}  // namespace motorlab

#endif  // MOTORLAB_ALGORITHMS_ONLINE_IDENTIFICATION_H
