#include "trajectory.h"

#include <algorithm>
#include <cmath>

namespace motorlab {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr int kTones = 4;

// Quintic smoothstep 0 -> 1 on x in [0, 1], with its first and second derivatives in x
void smoothstep(double x, double& s, double& ds, double& dds) {
  x = std::clamp(x, 0.0, 1.0);
  s = x * x * x * (10.0 - 15.0 * x + 6.0 * x * x);
  ds = 30.0 * x * x * (1.0 - x) * (1.0 - x);
  dds = 60.0 * x * (1.0 - x) * (1.0 - 2.0 * x);
}

}  // namespace

const char* shapeName(ProfileShape shape) {
  switch (shape) {
    case ProfileShape::Sine: return "sine";
    case ProfileShape::MultiSine: return "multisine";
    case ProfileShape::Chirp: return "chirp";
  }
  return "multisine";
}

bool shapeFromName(const std::string& name, ProfileShape& shape) {
  for (ProfileShape s : {ProfileShape::Sine, ProfileShape::MultiSine, ProfileShape::Chirp}) {
    if (name == shapeName(s)) {
      shape = s;
      return true;
    }
  }
  return false;
}

ExcitationProfile::ExcitationProfile(const ProfileSpec& spec) : spec_(spec) {
  spec_.fade = std::clamp(spec_.fade, 1e-3, 0.5 * spec_.duration);
  if (spec_.shape == ProfileShape::MultiSine) {
    for (int k = 0; k < kTones; ++k) {
      frequencies_.push_back(spec_.f_min * std::pow(spec_.f_max / spec_.f_min, double(k) / (kTones - 1)));
      phases_.push_back(-kPi * k * (k - 1) / kTones);  // Schroeder phases: low peak for the power
    }
  }
}

ProfilePoint ExcitationProfile::at(double t) const {
  const double d = spec_.duration, f = spec_.fade;
  if (t <= 0.0 || t >= d) {
    return {};
  }
  // Envelope: smooth fade-in and fade-out
  double e, de, dde;
  if (t < f) {
    smoothstep(t / f, e, de, dde);
    de /= f;
    dde /= f * f;
  } else if (t > d - f) {
    smoothstep((d - t) / f, e, de, dde);
    de = -de / f;
    dde /= f * f;
  } else {
    e = 1.0, de = 0.0, dde = 0.0;
  }
  // Carrier
  double s = 0.0, ds = 0.0, dds = 0.0;
  switch (spec_.shape) {
    case ProfileShape::Sine: {
      const double w = 2.0 * kPi * spec_.frequency;
      s = std::sin(w * t), ds = w * std::cos(w * t), dds = -w * w * s;
      break;
    }
    case ProfileShape::MultiSine:
      for (size_t k = 0; k < frequencies_.size(); ++k) {
        const double w = 2.0 * kPi * frequencies_[k], weight = 1.0 / frequencies_.size();
        const double phase = w * t + phases_[k];
        s += weight * std::sin(phase);
        ds += weight * w * std::cos(phase);
        dds -= weight * w * w * std::sin(phase);
      }
      break;
    case ProfileShape::Chirp: {
      const double sweep = (spec_.f_max - spec_.f_min) / d;
      const double phase = 2.0 * kPi * (spec_.f_min * t + 0.5 * sweep * t * t);
      const double rate = 2.0 * kPi * (spec_.f_min + sweep * t);
      s = std::sin(phase), ds = rate * std::cos(phase);
      dds = 2.0 * kPi * sweep * std::cos(phase) - rate * rate * s;
      break;
    }
  }
  return {e * s, de * s + e * ds, dde * s + 2.0 * de * ds + e * dds};
}

double ExcitationProfile::maxRate() const {
  const double envelope = 1.875 / spec_.fade;  // peak rate of the quintic fade
  switch (spec_.shape) {
    case ProfileShape::Sine: return 2.0 * kPi * spec_.frequency + envelope;
    case ProfileShape::MultiSine: {
      double sum = 0.0;
      for (double f : frequencies_) sum += 2.0 * kPi * f / frequencies_.size();
      return sum + envelope;
    }
    case ProfileShape::Chirp: return 2.0 * kPi * spec_.f_max + envelope;
  }
  return envelope;
}

double ExcitationProfile::maxAcceleration() const {
  const double top = spec_.shape == ProfileShape::Sine ? spec_.frequency : spec_.f_max;
  const double w = 2.0 * kPi * top;
  return w * w + 2.0 * (1.875 / spec_.fade) * w + 5.8 / (spec_.fade * spec_.fade);
}

double ExcitationProfile::lowestFrequency() const {
  return spec_.shape == ProfileShape::Sine ? spec_.frequency : spec_.f_min;
}

ProfilePoint minimumJerk(double from, double to, double duration, double t) {
  if (duration <= 0.0 || t >= duration) {
    return {to, 0.0, 0.0};
  }
  if (t <= 0.0) {
    return {from, 0.0, 0.0};
  }
  double s, ds, dds;
  smoothstep(t / duration, s, ds, dds);
  const double span = to - from;
  return {from + span * s, span * ds / duration, span * dds / (duration * duration)};
}

double minimumJerkDuration(double distance, double max_velocity) {
  return max_velocity > 0.0 ? 1.875 * std::abs(distance) / max_velocity : 0.0;
}

ProfilePoint cubicInterpolate(const std::vector<Keyframe>& keyframes, double t) {
  if (keyframes.empty()) {
    return {};
  }
  if (t <= keyframes.front().t) {
    return {keyframes.front().x, 0.0, 0.0};
  }
  for (size_t i = 0; i + 1 < keyframes.size(); ++i) {
    const Keyframe& a = keyframes[i];
    const Keyframe& b = keyframes[i + 1];
    if (t > b.t) continue;
    // Hermite basis on s in [0, 1]: the cubic through both values with both slopes
    const double h = b.t - a.t, s = (t - a.t) / h, s2 = s * s, s3 = s2 * s;
    const double x = (2 * s3 - 3 * s2 + 1) * a.x + (s3 - 2 * s2 + s) * h * a.rate + (-2 * s3 + 3 * s2) * b.x +
                     (s3 - s2) * h * b.rate;
    const double rate = (6 * s2 - 6 * s) * a.x / h + (3 * s2 - 4 * s + 1) * a.rate + (-6 * s2 + 6 * s) * b.x / h +
                        (3 * s2 - 2 * s) * b.rate;
    const double acceleration =
      ((12 * s - 6) * a.x / h + (6 * s - 4) * a.rate + (-12 * s + 6) * b.x / h + (6 * s - 2) * b.rate) / h;
    return {x, rate, acceleration};
  }
  return {keyframes.back().x, 0.0, 0.0};
}

// ---- BAM trajectories ----

namespace {

constexpr double kBamDuration = 6.0;  // s, every BAM trajectory

// The original trajectory at time u in [0, 6]: target, d target / du, torque enabled
TrajectoryTarget bamAt(BamShape shape, double u) {
  switch (shape) {
    case BamShape::LiftAndDrop: {
      const ProfilePoint p = cubicInterpolate({{0.0, 0.0, 0.0}, {2.0, -kPi / 2, 0.0}}, u);
      return {p.value, p.rate, u < 2.0};
    }
    case BamShape::SinTimeSquare:
      return {std::sin(u * u), 2.0 * u * std::cos(u * u), true};
    case BamShape::UpAndDown: {
      const ProfilePoint p = cubicInterpolate({{0.0, 0.0, 0.0}, {3.0, kPi / 2, 0.0}, {6.0, 0.8 * kPi / 2, 0.0}}, u);
      return {p.value, p.rate, true};
    }
    case BamShape::HalfSine:
      return {std::sin(u / 2) * kPi / 2, std::cos(u / 2) * kPi / 4, true};
    case BamShape::Steps: {
      static const double stages[][2] = {{0, 0}, {1, 0.75}, {2.5, 1.55}, {4, 0.75}, {5, 0}};
      double x = 0.0;
      for (const auto& stage : stages) {
        if (u >= stage[0]) x = stage[1];
      }
      return {x, 0.0, true};
    }
    case BamShape::SinSin:
      return {std::sin(u) * kPi / 2 + 0.5 * std::sin(5 * u) * std::sin(2 * u),
              std::cos(u) * kPi / 2 + 0.5 * (5 * std::cos(5 * u) * std::sin(2 * u) + 2 * std::sin(5 * u) * std::cos(2 * u)),
              true};
    case BamShape::Nothing:
      return {0.0, 0.0, false};
  }
  return {};
}

}  // namespace

const std::vector<BamShape>& bamShapes() {
  static const std::vector<BamShape> shapes = {BamShape::LiftAndDrop, BamShape::SinTimeSquare, BamShape::UpAndDown,
                                               BamShape::HalfSine,    BamShape::Steps,         BamShape::SinSin,
                                               BamShape::Nothing};
  return shapes;
}

const char* bamName(BamShape shape) {
  switch (shape) {
    case BamShape::LiftAndDrop: return "lift_and_drop";
    case BamShape::SinTimeSquare: return "sin_time_square";
    case BamShape::UpAndDown: return "up_and_down";
    case BamShape::HalfSine: return "half_sine";
    case BamShape::Steps: return "steps";
    case BamShape::SinSin: return "sin_sin";
    case BamShape::Nothing: return "nothing";
  }
  return "sin_time_square";
}

bool bamFromName(const std::string& name, BamShape& shape) {
  for (BamShape s : bamShapes()) {
    if (name == bamName(s)) {
      shape = s;
      return true;
    }
  }
  return false;
}

BamTrajectory::BamTrajectory(BamShape shape, double scale, double stretch)
    : shape_(shape), scale_(scale), stretch_(std::max(stretch, 1e-3)) {}

TrajectoryTarget BamTrajectory::at(double t) const {
  const double u = t / stretch_;
  TrajectoryTarget target = bamAt(shape_, std::clamp(u, 0.0, kBamDuration));
  target.position *= scale_;
  target.velocity = u < kBamDuration ? target.velocity * scale_ / stretch_ : 0.0;  // held after the end
  return target;
}

void BamTrajectory::bounds(double& min_position, double& max_position, double& max_speed) const {
  min_position = max_position = scale_ * bamAt(shape_, 0.0).position;
  max_speed = 0.0;
  for (double t = 0.0; t <= duration(); t += 1e-3 * stretch_) {
    const TrajectoryTarget target = at(t);
    if (!target.enabled) continue;
    min_position = std::min(min_position, target.position);
    max_position = std::max(max_position, target.position);
    max_speed = std::max(max_speed, std::abs(target.velocity));
  }
}

bool BamTrajectory::releases() const {
  for (double u = 0.0; u <= kBamDuration; u += 1e-3) {
    if (!bamAt(shape_, u).enabled) return true;
  }
  return false;
}

}  // namespace motorlab
