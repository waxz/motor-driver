// Devices on a CAN bus, and the system of one bus with its devices.
//
// Every device is three things bound together (see drivers/README.md):
//
//   the flow         core/lifecycle.h: the standard states (offline, standby, operational, fault)
//                    and transitions every device follows, protocol-free
//   the translation  what the device's data means: unified Command / Feedback / SensorReading <-> the
//                    protocol's values (Damiao codec, CiA 402 profiles "cia402" / "dm_canopen", CiA 406)
//   the transport    the hardware SDK layer: a CanBus adapter (socketcan, a USB2CAN SDK, shm, sim)
//
// A device class binds them: it implements the flow's steps (probe, configure, start, stop,
// clearFault, health) and the exchanges (transact / poll / sample) with its protocol session, using its
// translation; the public API (enable, send, read) is fixed here and goes through the flow.
//
//   CanDevice                      name, network, the flow
//     ├─ CanActuator               enable / disable / send(Command) / read() -> Feedback
//     │    "damiao"  DamiaoMotor     drivers/damiao/damiao_can_driver.h
//     │    "cia402"  Cia402Drive     drivers/canopen/cia402_drive.h, "profile": "cia402" | "dm_canopen" | ...
//     ├─ CanSensor                 read() -> SensorReading
//     │    "cia406"  Cia406Encoder   drivers/canopen/cia406_encoder.h
//     └─ "canopen"  CanOpenDevice  any CANopen node: NMT, SDO, PDO access
//
//   {"driver": "can",
//    "bus": {"bus": "socketcan", "interface": "can0"},
//    "devices": [{"protocol": "damiao", "name": "hip",  "type": "DM4310", "id": 1, "master": 17},
//                {"protocol": "cia402", "name": "knee", "node": 3, "profile": "dm_canopen"},
//                {"protocol": "cia406", "name": "knee_enc", "node": 5, "counts_per_rev": 16384}]}
//
//   auto system = CanSystem::open(config);     // every device: connect (probe, configure) -> standby;
//                                               // sensors and nodes then start (streaming): "autostart"
//   auto& arm = system->actuators();           // ActuatorDriver: hip, knee (config order)
//   arm.enable(1);                             // the flow: standby -> starting -> operational
//   auto* knee = system->device<Cia402Drive>("knee");
//   knee->lifecycle().state();                 // where the flow is, and why (reason(), history())
//
// openDriver({"driver": "can", ...}) gives the actuators alone (the driver keeps the system).
// A new device type: derive from CanActuator / CanSensor / CanDevice, implement the steps and the
// exchange, registerCanDevice("name", factory). A new board: an adapter. A new vendor's CANopen
// drive: often only a CiA 402 profile (drivers/canopen/cia402_profile.h).

#ifndef MOTORLAB_DRIVERS_CAN_CAN_DEVICE_H
#define MOTORLAB_DRIVERS_CAN_CAN_DEVICE_H

#include "core/actuator.h"
#include "core/lifecycle.h"
#include "core/sensor.h"
#include "drivers/can/can_network.h"

#include <nlohmann/json.hpp>

#include <functional>
#include <memory>
#include <string>
#include <vector>

namespace motorlab {

class CanOpenNode;  // drivers/canopen/canopen_node.h

class CanDevice : public LifecycleSteps {
public:
  ~CanDevice() override = default;
  const std::string& name() const { return name_; }
  virtual std::string protocol() const = 0;  // the registry name: "damiao", "cia402", ...
  virtual std::string kind() const = 0;      // "actuator", "sensor", "node"
  virtual std::string model() const { return protocol(); }

  // The CAN ids this device receives (fixed once attached)
  virtual std::vector<uint32_t> receiveIds() const = 0;
  virtual void onFrame(const CanFrame& frame) = 0;

  // The standard flow, bound to this device's steps
  Lifecycle& lifecycle() { return lifecycle_; }
  const Lifecycle& lifecycle() const { return lifecycle_; }
  // Start (output on / streaming) right after connecting: sensors and nodes by default, never motors
  virtual bool autostart() const { return false; }

  // CANopen devices: their node (SDO / NMT / PDO access); nullptr otherwise
  virtual CanOpenNode* canopen() { return nullptr; }

  CanNetwork& network() { return net_; }

protected:
  CanDevice(std::string name, CanNetwork& net) : name_(std::move(name)), net_(net), lifecycle_(*this, name_) {
    lifecycle_.setClock([this] { return net_.now(); });
  }
  std::string name_;
  CanNetwork& net_;
  Lifecycle lifecycle_;
};

// Motors and servos. The public calls go through the flow; a protocol implements transact / poll
class CanActuator : public CanDevice {
public:
  std::string kind() const override { return "actuator"; }

  bool enable() { return lifecycle_.start(); }  // standby -> operational (a fault is reset first)
  void disable() { lifecycle_.stop(); }         // operational -> standby
  // One exchange: the command (taken in standby / operational, else rejected), the device's reply
  Feedback send(const Command& command);
  // The device's state without a new command
  Feedback read();

protected:
  using CanDevice::CanDevice;
  virtual Feedback transact(const Command& command) = 0;  // the command out, the reply back
  virtual Feedback poll() = 0;                            // a status request
  Feedback last_;                                         // the latest reply
};

// Encoders and other measuring devices
class CanSensor : public CanDevice {
public:
  std::string kind() const override { return "sensor"; }
  bool autostart() const override { return true; }
  virtual std::string sensorKind() const = 0;  // "encoder", ...
  SensorReading read();

protected:
  using CanDevice::CanDevice;
  virtual SensorReading sample() = 0;
};

// ---- registry: protocol name -> factory ----
// `entry` is the device's object in "devices" (plus the system's defaults, e.g. "reply_timeout")
using CanDeviceFactory = std::function<std::unique_ptr<CanDevice>(const nlohmann::json& entry, CanNetwork& net)>;
void registerCanDevice(const std::string& protocol, CanDeviceFactory factory);
std::vector<std::string> registeredCanDevices();
// Registers every device type of this library: damiao, cia402, cia406, canopen
void registerBuiltinCanDevices();

class CanActuatorDriver;
class CanSensorDriver;

class CanSystem : public std::enable_shared_from_this<CanSystem> {
public:
  // nullptr (reason on stderr) if the bus does not open, a protocol is unknown, or a device does not connect
  static std::shared_ptr<CanSystem> open(const nlohmann::json& config);
  ~CanSystem();

  CanNetwork& network() { return *net_; }
  size_t deviceCount() const { return devices_.size(); }
  CanDevice& device(size_t i) { return *devices_[i]; }
  CanDevice* device(const std::string& name);
  template <class T>
  T* device(const std::string& name) {
    return dynamic_cast<T*>(device(name));
  }

  // The actuators as one ActuatorDriver, the sensors as one SensorDriver (config order)
  CanActuatorDriver& actuators() { return *actuators_; }
  CanSensorDriver& sensors() { return *sensors_; }
  const std::vector<CanActuator*>& actuatorDevices() const { return actuator_list_; }
  const std::vector<CanSensor*>& sensorDevices() const { return sensor_list_; }

  // Every device through the flow's close (outputs off, released); the system is unusable afterwards
  void close();

private:
  CanSystem() = default;
  std::unique_ptr<CanNetwork> net_;
  std::vector<std::unique_ptr<CanDevice>> devices_;
  std::vector<CanActuator*> actuator_list_;
  std::vector<CanSensor*> sensor_list_;
  std::unique_ptr<CanActuatorDriver> actuators_;
  std::unique_ptr<CanSensorDriver> sensors_;
  bool closed_ = false;
};

// The system's actuators behind the unified API. From openDriver it owns the system (`keep`)
class CanActuatorDriver : public ActuatorDriver {
public:
  explicit CanActuatorDriver(CanSystem& system, std::shared_ptr<CanSystem> keep = nullptr)
      : system_(system), keep_(std::move(keep)) {}
  size_t size() const override { return system_.actuatorDevices().size(); }
  std::string name(size_t motor) const override { return system_.actuatorDevices()[motor]->name(); }
  std::string model(size_t motor) const override { return system_.actuatorDevices()[motor]->model(); }
  bool enable(size_t motor) override { return device(motor).enable(); }
  void disable(size_t motor) override { device(motor).disable(); }
  Feedback send(size_t motor, const Command& command) override { return device(motor).send(command); }
  Feedback read(size_t motor) override { return device(motor).read(); }
  double now() override { return system_.network().now(); }
  void wait(double dt) override { system_.network().wait(dt); }

  CanActuator& device(size_t motor) const { return *system_.actuatorDevices()[motor]; }
  CanSystem& system() { return system_; }
  std::string busName() const { return system_.network().name(); }

private:
  CanSystem& system_;
  std::shared_ptr<CanSystem> keep_;
};

class CanSensorDriver : public SensorDriver {
public:
  explicit CanSensorDriver(CanSystem& system) : system_(system) {}
  size_t size() const override { return system_.sensorDevices().size(); }
  std::string name(size_t i) const override { return system_.sensorDevices()[i]->name(); }
  std::string kind(size_t i) const override { return system_.sensorDevices()[i]->sensorKind(); }
  SensorReading read(size_t i) override { return system_.sensorDevices()[i]->read(); }
  double now() override { return system_.network().now(); }
  CanSensor& device(size_t i) const { return *system_.sensorDevices()[i]; }

private:
  CanSystem& system_;
};

// openDriver("can"): the system's actuators; the driver keeps the system alive
std::unique_ptr<ActuatorDriver> openCanDriver(const nlohmann::json& config);
// The config of the older "damiao_can" driver ("motors": [...]) as a "can" config
nlohmann::json damiaoCanConfig(const nlohmann::json& config);
// Registers "can" and "damiao_can" with openDriver (and the built-in device types)
void registerCanDrivers();

}  // namespace motorlab

#endif  // MOTORLAB_DRIVERS_CAN_CAN_DEVICE_H
