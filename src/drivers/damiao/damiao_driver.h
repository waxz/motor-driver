// Production driver: real Damiao motors through the DM SDK (USB-CAN adapter, Linux serial port),
// behind the unified ActuatorDriver API. No simulation code.
//
// Config:
//   {"driver": "damiao", "port": "/dev/ttyACM0", "baud": 921600,
//    "motors": [{"name": "joint1", "type": "DM4310", "id": 1, "master": 17}, ...]}
//
// Generic commands map to DM modes (damiao_protocol.h); the driver switches a motor's mode when a
// command needs another one. All motors are disabled when the driver is destroyed.

#ifndef MOTORLAB_DRIVERS_DAMIAO_DRIVER_H
#define MOTORLAB_DRIVERS_DAMIAO_DRIVER_H

#include "core/actuator.h"

#include <memory>

namespace motorlab {

class DamiaoDriver : public ActuatorDriver {
public:
  // nullptr (reason on stderr) if the config is invalid or the port cannot be opened
  static std::unique_ptr<DamiaoDriver> open(const nlohmann::json& config);
  ~DamiaoDriver() override;

  size_t size() const override;
  std::string name(size_t motor) const override;
  std::string model(size_t motor) const override;
  bool enable(size_t motor) override;
  void disable(size_t motor) override;
  Feedback send(size_t motor, const Command& command) override;
  Feedback read(size_t motor) override;
  double now() override;
  void wait(double dt) override;

private:
  struct Impl;  // DM SDK objects, kept out of this header
  explicit DamiaoDriver(std::unique_ptr<Impl> impl);
  std::unique_ptr<Impl> impl_;
};

// Registers the factory as "damiao" for openDriver()
void registerDamiaoDriver();

}  // namespace motorlab

#endif  // MOTORLAB_DRIVERS_DAMIAO_DRIVER_H
