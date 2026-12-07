#include "estimation.h"

#include <Eigen/Dense>

#include <algorithm>
#include <cmath>

namespace motorlab {

Derivatives estimateDerivatives(const std::vector<double>& t, const std::vector<double>& q, double half_window) {
  const size_t n = std::min(t.size(), q.size());
  Derivatives d;
  d.position.resize(n);
  d.velocity.resize(n);
  d.acceleration.resize(n);
  size_t lo = 0, hi = 0;  // window [lo, hi)
  for (size_t i = 0; i < n; ++i) {
    while (lo < i && t[lo] < t[i] - half_window) ++lo;
    while (hi < n && t[hi] <= t[i] + half_window) ++hi;
    // Least squares q = a + b s + c s^2 with s = t - t[i]; normal equations on sums of powers
    Eigen::Matrix3d a = Eigen::Matrix3d::Zero();
    Eigen::Vector3d b = Eigen::Vector3d::Zero();
    for (size_t j = lo; j < hi; ++j) {
      const double s = t[j] - t[i];
      const Eigen::Vector3d phi(1.0, s, s * s);
      a += phi * phi.transpose();
      b += phi * q[j];
    }
    if (hi - lo >= 3) {
      const Eigen::Vector3d c = a.ldlt().solve(b);
      d.position[i] = c[0];
      d.velocity[i] = c[1];
      d.acceleration[i] = 2.0 * c[2];
    } else {  // too few samples (edges of very short logs)
      d.position[i] = q[i];
    }
  }
  return d;
}

TrackingObserver::TrackingObserver(double bandwidth_hz, double damping) {
  setBandwidth(bandwidth_hz, damping);
}

void TrackingObserver::setBandwidth(double bandwidth_hz, double damping) {
  wn_ = 2.0 * M_PI * bandwidth_hz;
  zeta_ = damping;
}

void TrackingObserver::reset(double position, double velocity) {
  position_ = position;
  velocity_ = velocity;
}

void TrackingObserver::update(double measured, double dt, double acceleration) {
  if (dt <= 0.0) {
    return;
  }
  // Discrete alpha-beta tracker: predict with the (optional) acceleration, correct with the
  // measurement. Both poles at z = exp(-wn dt) (critically damped), adjusted by the damping
  // ratio: stable for any bandwidth and step, unlike an Euler-integrated observer.
  const double z = std::exp(-wn_ * dt / std::max(zeta_, 1e-3));
  const double alpha = 1.0 - z * z;
  const double beta = (1.0 - z) * (1.0 - z);
  const double predicted_position = position_ + velocity_ * dt + 0.5 * acceleration * dt * dt;
  const double predicted_velocity = velocity_ + acceleration * dt;
  const double residual = measured - predicted_position;
  position_ = predicted_position + alpha * residual;
  velocity_ = predicted_velocity + beta / dt * residual;
}

KinematicTracker::KinematicTracker(double bandwidth_hz) {
  setBandwidth(bandwidth_hz);
}

void KinematicTracker::reset(double position, double velocity, double acceleration) {
  position_ = position;
  velocity_ = velocity;
  acceleration_ = acceleration;
}

void KinematicTracker::update(double measured, double dt) {
  if (dt <= 0.0) {
    return;
  }
  // Critically damped alpha-beta-gamma: all three poles at theta = exp(-wn dt)
  const double theta = std::exp(-wn_ * dt);
  const double g = 1.0 - theta * theta * theta;
  const double h = 1.5 * (1.0 - theta) * (1.0 - theta) * (1.0 + theta);
  const double k = 0.5 * (1.0 - theta) * (1.0 - theta) * (1.0 - theta);
  const double predicted_position = position_ + velocity_ * dt + 0.5 * acceleration_ * dt * dt;
  const double predicted_velocity = velocity_ + acceleration_ * dt;
  const double residual = measured - predicted_position;
  position_ = predicted_position + g * residual;
  velocity_ = predicted_velocity + h / dt * residual;
  acceleration_ += 2.0 * k / (dt * dt) * residual;
}

}  // namespace motorlab
