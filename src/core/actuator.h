// Unified actuator API: the same calls control real motors or simulated ones.
//
//   motorlab::registerDamiaoDriver();   // production: drivers/damiao
//   motorlab::registerSimDriver();      // simulation: sim/sim_driver.h
//   auto driver = motorlab::openDriver(config);  // {"driver": "damiao" | "sim", ...}
//   driver->enable(0);
//   while (running) {
//     Feedback f = driver->send(0, command);    // command + the drive's reply
//     ...
//     driver->wait(0.002);                       // real: sleep to the next tick; sim: advance
//   }
//
// Control code written against ActuatorDriver runs unchanged on hardware and in simulation;
// only the config changes. Drivers register a factory by name; the application decides which
// ones it links (production code links no simulation).

#ifndef MOTORLAB_CORE_ACTUATOR_H
#define MOTORLAB_CORE_ACTUATOR_H

#include "types.h"

#include <nlohmann/json_fwd.hpp>

#include <functional>
#include <memory>
#include <string>
#include <vector>

namespace motorlab {

class ActuatorDriver {
public:
  virtual ~ActuatorDriver() = default;

  virtual size_t size() const = 0;                       // number of motors
  virtual std::string name(size_t motor) const = 0;      // from the config, e.g. "joint1"
  virtual std::string model(size_t motor) const = 0;     // e.g. "DM4310"

  virtual bool enable(size_t motor) = 0;
  virtual void disable(size_t motor) = 0;
  // Sends a command (switching the drive's mode if needed) and returns the drive's reply
  virtual Feedback send(size_t motor, const Command& command) = 0;
  // Latest state without a new command
  virtual Feedback read(size_t motor) = 0;

  virtual double now() = 0;          // s, monotonic (wall clock on hardware, simulated time in sim)
  virtual void wait(double dt) = 0;  // pace a control loop: until `dt` after the previous wait
};

using DriverFactory = std::function<std::unique_ptr<ActuatorDriver>(const nlohmann::json& config)>;

// Makes a driver available to openDriver under `name`
void registerDriver(const std::string& name, DriverFactory factory);
std::vector<std::string> registeredDrivers();

// config["driver"] names the factory; the rest of the config is the driver's.
// nullptr (reason on stderr) if unknown or if the driver fails to start.
std::unique_ptr<ActuatorDriver> openDriver(const nlohmann::json& config);
std::unique_ptr<ActuatorDriver> openDriverFile(const std::string& path);  // the config as a JSON file

}  // namespace motorlab

#endif  // MOTORLAB_CORE_ACTUATOR_H
