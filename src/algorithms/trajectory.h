// Smooth reference signals: excitation profiles and point-to-point moves.
//
// Every signal is C2-continuous (value, rate and acceleration have no jumps), including at the
// start and end, so commands stay physically realizable: no torque, velocity or position steps.
//
//   ExcitationProfile profile({ProfileShape::MultiSine, 0.5, 0.2, 2.0, 20.0, 2.0});
//   ProfilePoint p = profile.at(t);   // normalized: |value| <= 1, zero outside [0, duration]
//   position = center + amplitude * p.value;  velocity = amplitude * p.rate;

#ifndef MOTORLAB_ALGORITHMS_TRAJECTORY_H
#define MOTORLAB_ALGORITHMS_TRAJECTORY_H

#include <string>
#include <vector>

namespace motorlab {

enum class ProfileShape {
  Sine,       // one tone at `frequency`
  MultiSine,  // several tones log-spaced in [f_min, f_max], low crest factor phases
  Chirp,      // frequency sweeping linearly from f_min to f_max
};
const char* shapeName(ProfileShape shape);
bool shapeFromName(const std::string& name, ProfileShape& shape);

struct ProfileSpec {
  ProfileShape shape = ProfileShape::MultiSine;
  double frequency = 0.5;  // Hz, Sine
  double f_min = 0.2;      // Hz, MultiSine and Chirp
  double f_max = 2.0;      // Hz
  double duration = 20.0;  // s
  double fade = 2.0;       // s of smooth fade-in and fade-out
};

struct ProfilePoint {
  double value = 0.0;
  double rate = 0.0;          // d value / dt
  double acceleration = 0.0;  // d2 value / dt2
};

class ExcitationProfile {
public:
  explicit ExcitationProfile(const ProfileSpec& spec);

  const ProfileSpec& spec() const { return spec_; }
  ProfilePoint at(double t) const;
  // Upper bounds of |rate| and |acceleration| for unit amplitude (to fit speed limits)
  double maxRate() const;
  double maxAcceleration() const;
  double lowestFrequency() const;

private:
  ProfileSpec spec_;
  std::vector<double> frequencies_;  // MultiSine tones
  std::vector<double> phases_;
};

// Minimum-jerk move from `from` to `to` in `duration` (zero velocity and acceleration at both ends)
ProfilePoint minimumJerk(double from, double to, double duration, double t);
// Shortest minimum-jerk duration that keeps the peak speed under max_velocity
double minimumJerkDuration(double distance, double max_velocity);

// Cubic Hermite interpolation through keyframes {t, x, dx/dt} sorted by time; the first / last
// value before / after them (as BAM's cubic_interpolate)
struct Keyframe {
  double t, x, rate;
};
ProfilePoint cubicInterpolate(const std::vector<Keyframe>& keyframes, double t);

// BAM's identification trajectories (Rhoban/bam, bam/trajectory.py): absolute position targets
// for a pendulum hanging at q = 0, 6 s each, streamed to a position servo. Some release the
// motor (torque off) to record the free fall. Unlike ExcitationProfile they are not smooth at
// their ends (sin_time_square, half_sine and sin_sin start with a speed, steps jump) and not
// scaled to any limits: BamTrajectory adds an amplitude scale and a time stretch.
//   lift_and_drop    cubic to -pi/2 in 2 s, then released: low-speed friction, backdrivability
//   sin_time_square  sin(t^2): ever faster, a wide speed range in one run (BAM's main one)
//   up_and_down      slow cubic 0 -> pi/2 -> 0.8 pi/2: static and load-dependent friction
//   half_sine        sin(t/2) pi/2: slow
//   steps            0, 0.75, 1.55, 0.75, 0 rad held 1-1.5 s each: the drive's own step response
//   sin_sin          sin(t) pi/2 + 0.5 sin(5t) sin(2t): broad speeds and accelerations
//   nothing          released the whole time: the passive swing
enum class BamShape { LiftAndDrop, SinTimeSquare, UpAndDown, HalfSine, Steps, SinSin, Nothing };
const char* bamName(BamShape shape);
bool bamFromName(const std::string& name, BamShape& shape);
const std::vector<BamShape>& bamShapes();

struct TrajectoryTarget {
  double position = 0.0;  // rad
  double velocity = 0.0;  // rad/s, d position / dt
  bool enabled = true;    // false: torque off (motor released)
};

class BamTrajectory {
public:
  // position(t) = scale * bam(t / stretch): stretch > 1 is slower (and longer)
  explicit BamTrajectory(BamShape shape, double scale = 1.0, double stretch = 1.0);

  BamShape shape() const { return shape_; }
  double duration() const { return 6.0 * stretch_; }
  TrajectoryTarget at(double t) const;  // t in [0, duration]; the end target after it

  // Over the enabled part: position range and peak speed (to check against limits)
  void bounds(double& min_position, double& max_position, double& max_speed) const;
  bool releases() const;  // has a part with the motor released

private:
  BamShape shape_;
  double scale_, stretch_;
};

}  // namespace motorlab

#endif  // MOTORLAB_ALGORITHMS_TRAJECTORY_H
