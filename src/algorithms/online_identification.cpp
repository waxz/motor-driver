#include "online_identification.h"

#include <algorithm>
#include <cmath>

namespace motorlab {

OnlineDynamicsEstimator::OnlineDynamicsEstimator(const Options& options) : options_(options) {
  mask_ << (options.inertia ? 1.0 : 0.0), (options.gravity ? 1.0 : 0.0), (options.gravity ? 1.0 : 0.0),
    (options.coulomb ? 1.0 : 0.0), (options.viscous ? 1.0 : 0.0), (options.bias ? 1.0 : 0.0);
  reset();
}

void OnlineDynamicsEstimator::reset() {
  theta_.setZero();
  p_ = (options_.initial_covariance * mask_).asDiagonal();
  residual_square_ = 0.0;
  samples_ = 0;
  filtered_.setZero();
  filtered_torque_ = 0.0;
  filter_started_ = false;
}

OnlineDynamicsEstimator::Vector OnlineDynamicsEstimator::regressor(double q, double v, double a) const {
  Vector phi;
  phi << a, std::sin(q), std::cos(q), std::tanh(v / options_.sign_smoothing), v, 1.0;
  return phi.cwiseProduct(mask_);
}

bool OnlineDynamicsEstimator::update(double q, double v, double torque, double dt) {
  if (dt <= 0.0 || !std::isfinite(q) || !std::isfinite(v) || !std::isfinite(torque)) {
    return false;
  }
  // The same first-order low-pass on the torque and every regressor; the filtered velocity's own
  // derivative is the filtered acceleration (the inertia term needs no differentiation)
  Vector raw = regressor(q, v, 0.0);
  raw[0] = v;  // slot 0 filters the velocity
  if (!filter_started_) {
    filtered_ = raw;
    filtered_torque_ = torque;
    filter_started_ = true;
    return false;
  }
  const double alpha = 1.0 - std::exp(-2.0 * M_PI * options_.filter_bandwidth * dt);
  const double acceleration = alpha * (v - filtered_[0]) / dt;
  filtered_ += alpha * (raw - filtered_);
  filtered_torque_ += alpha * (torque - filtered_torque_);
  if (std::abs(v) < options_.min_speed) {
    return false;  // the filters keep running; only the estimate skips rest
  }
  Vector phi = filtered_;
  phi[0] = acceleration * mask_[0];
  return rls(phi, filtered_torque_);
}

bool OnlineDynamicsEstimator::updateWithAcceleration(double q, double v, double a, double torque) {
  if (std::abs(v) < options_.min_speed || !std::isfinite(torque) || !std::isfinite(a)) {
    return false;
  }
  return rls(regressor(q, v, a), torque);
}

bool OnlineDynamicsEstimator::rls(const Vector& phi, double torque) {
  const double lambda = options_.forgetting;
  const Vector p_phi = p_ * phi;
  const Vector gain = p_phi / (lambda + phi.dot(p_phi));
  const double error = torque - phi.dot(theta_);
  theta_ += gain * error;
  p_ = (p_ - gain * p_phi.transpose()) / lambda;
  p_ = 0.5 * (p_ + p_.transpose());  // keep it symmetric against round-off
  // Without excitation the forgetting factor inflates P without bound: cap it
  const double trace = p_.trace();
  if (trace > options_.max_covariance_trace) {
    p_ *= options_.max_covariance_trace / trace;
  }
  const double alpha = std::max(1.0 - lambda, 1e-3);
  residual_square_ += alpha * (error * error - residual_square_);
  ++samples_;
  return true;
}

OnlineDynamicsEstimator::Estimate OnlineDynamicsEstimator::estimate() const {
  Estimate e;
  e.inertia = theta_[0];
  e.gravity_amplitude = std::hypot(theta_[1], theta_[2]);
  e.gravity_phase = std::atan2(theta_[2], theta_[1]);
  e.coulomb = theta_[3];
  e.viscous = theta_[4];
  e.bias = theta_[5];
  e.residual_rms = std::sqrt(residual_square_);
  e.samples = samples_;
  return e;
}

double OnlineDynamicsEstimator::predictTorque(double q, double v, double a) const {
  return regressor(q, v, a).dot(theta_);
}

double OnlineDynamicsEstimator::gravityTorque(double q) const {
  return theta_[1] * std::sin(q) + theta_[2] * std::cos(q);
}

double OnlineDynamicsEstimator::frictionTorque(double v) const {
  return theta_[3] * std::tanh(v / options_.sign_smoothing) + theta_[4] * v;
}

}  // namespace motorlab
