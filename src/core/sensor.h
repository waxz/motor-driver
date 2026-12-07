// Unified sensor API, the counterpart of actuator.h for devices that only measure: encoders
// (absolute / incremental), later IMUs or force sensors. Same idea: real and simulated sensors behind
// one interface, chosen by config.
//
//   auto sensors = system->sensors();             // e.g. a CanSystem's CANopen encoders
//   SensorReading r = sensors.read(0);
//   if (!r.stale) use(r.position, r.velocity);

#ifndef MOTORLAB_CORE_SENSOR_H
#define MOTORLAB_CORE_SENSOR_H

#include <limits>
#include <string>

namespace motorlab {

struct SensorReading {
  double position = std::numeric_limits<double>::quiet_NaN();  // rad (encoders), NaN if not measured
  double velocity = std::numeric_limits<double>::quiet_NaN();  // rad/s, NaN if not measured
  double time = std::numeric_limits<double>::quiet_NaN();      // s, when it was measured (the driver's clock)
  bool stale = false;  // no new value since the last read (the values are the last known ones)
  int error = 0;       // device error code, 0 if none
};

class SensorDriver {
public:
  virtual ~SensorDriver() = default;
  virtual size_t size() const = 0;
  virtual std::string name(size_t sensor) const = 0;
  virtual std::string kind(size_t sensor) const = 0;  // e.g. "encoder"
  virtual SensorReading read(size_t sensor) = 0;
  virtual double now() = 0;
};

}  // namespace motorlab

#endif  // MOTORLAB_CORE_SENSOR_H
