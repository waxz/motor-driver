#include "drivers/can/can_device.h"

#include <iostream>
#include <map>
#include <mutex>
#include <set>

namespace motorlab {

// The built-in device types (their own files)
std::unique_ptr<CanDevice> makeDamiaoMotor(const nlohmann::json& entry, CanNetwork& net);    // damiao_can_driver.cpp
std::unique_ptr<CanDevice> makeCia402Drive(const nlohmann::json& entry, CanNetwork& net);    // cia402_drive.cpp
std::unique_ptr<CanDevice> makeCia406Encoder(const nlohmann::json& entry, CanNetwork& net);  // cia406_encoder.cpp
std::unique_ptr<CanDevice> makeCanOpenDevice(const nlohmann::json& entry, CanNetwork& net);  // canopen_node.cpp

namespace {

std::map<std::string, CanDeviceFactory>& registry() {
  static std::map<std::string, CanDeviceFactory> r;
  return r;
}
std::mutex& registryMutex() {
  static std::mutex m;
  return m;
}

CanDeviceFactory factoryFor(const std::string& protocol) {
  std::lock_guard<std::mutex> lock(registryMutex());
  const auto it = registry().find(protocol);
  return it == registry().end() ? CanDeviceFactory() : it->second;
}

}  // namespace

void registerCanDevice(const std::string& protocol, CanDeviceFactory factory) {
  std::lock_guard<std::mutex> lock(registryMutex());
  registry()[protocol] = std::move(factory);
}

std::vector<std::string> registeredCanDevices() {
  std::lock_guard<std::mutex> lock(registryMutex());
  std::vector<std::string> out;
  for (const auto& [name, _] : registry()) out.push_back(name);
  return out;
}

void registerBuiltinCanDevices() {
  static const bool done = [] {
    registerCanDevice("damiao", makeDamiaoMotor);
    registerCanDevice("cia402", makeCia402Drive);
    registerCanDevice("cia406", makeCia406Encoder);
    registerCanDevice("canopen", makeCanOpenDevice);
    return true;
  }();
  (void)done;
}

std::shared_ptr<CanSystem> CanSystem::open(const nlohmann::json& config) {
  registerBuiltinCanDevices();
  if (!config.contains("bus") || !config["bus"].is_object() || !config.contains("devices") ||
      !config["devices"].is_array() || config["devices"].empty()) {
    std::cerr << "can: config needs a \"bus\" object and a non-empty \"devices\" list\n";
    return nullptr;
  }
  // Every device entry with the system's defaults and a unique name
  std::vector<nlohmann::json> entries;
  std::set<std::string> names;
  for (const auto& d : config["devices"]) {
    nlohmann::json e = d;
    if (!e.contains("protocol") || !e["protocol"].is_string()) {
      std::cerr << "can: every device needs \"protocol\" (known:";
      for (const auto& p : registeredCanDevices()) std::cerr << ' ' << p;
      std::cerr << ")\n";
      return nullptr;
    }
    if (!e.contains("name")) e["name"] = e["protocol"].get<std::string>() + std::to_string(entries.size());
    if (!names.insert(e["name"].get<std::string>()).second) {
      std::cerr << "can: two devices are named \"" << e["name"].get<std::string>() << "\"\n";
      return nullptr;
    }
    for (const char* key : {"reply_timeout", "sdo_timeout"}) {
      if (!e.contains(key) && config.contains(key)) e[key] = config[key];
    }
    entries.push_back(std::move(e));
  }
  nlohmann::json bus = config["bus"];
  if (!bus.contains("devices") && !bus.contains("motors")) bus["devices"] = entries;  // a simulated bus builds their twins
  auto transport = openCanBus(bus);
  if (!transport) return nullptr;

  std::shared_ptr<CanSystem> system(new CanSystem());
  system->net_ = std::make_unique<CanNetwork>(std::move(transport));
  system->net_->bus().flush();
  for (const auto& e : entries) {
    const std::string protocol = e["protocol"].get<std::string>();
    const CanDeviceFactory factory = factoryFor(protocol);
    if (!factory) {
      std::cerr << "can: unknown device protocol \"" << protocol << "\" (known:";
      for (const auto& p : registeredCanDevices()) std::cerr << ' ' << p;
      std::cerr << ")\n";
      return nullptr;
    }
    auto device = factory(e, *system->net_);
    if (!device) return nullptr;  // the factory said why
    system->net_->attach(device.get());
    if (auto* a = dynamic_cast<CanActuator*>(device.get())) system->actuator_list_.push_back(a);
    if (auto* s = dynamic_cast<CanSensor*>(device.get())) system->sensor_list_.push_back(s);
    system->devices_.push_back(std::move(device));
  }
  // The flow: every device connects (probe, configure -> standby); sensors and nodes then start
  for (auto& d : system->devices_) {
    Lifecycle& flow = d->lifecycle();
    if (!(flow.connect() && (!d->autostart() || flow.start()))) {
      std::cerr << "can: " << d->name() << " (" << d->protocol() << ") on " << system->net_->name() << ": "
                << flow.reason() << '\n';
      const CanBusState s = system->net_->bus().state();
      if (!s.last_error.empty()) std::cerr << "can: bus " << canHealthName(s.health) << ": " << s.last_error << '\n';
      system->close();
      return nullptr;
    }
  }
  system->actuators_ = std::make_unique<CanActuatorDriver>(*system);
  system->sensors_ = std::make_unique<CanSensorDriver>(*system);
  return system;
}

CanSystem::~CanSystem() { close(); }

void CanSystem::close() {
  if (closed_) return;
  closed_ = true;
  for (auto it = devices_.rbegin(); it != devices_.rend(); ++it) (*it)->lifecycle().close();
}

CanDevice* CanSystem::device(const std::string& name) {
  for (auto& d : devices_) {
    if (d->name() == name) return d.get();
  }
  return nullptr;
}

// ---- the public calls, through the flow ----
Feedback CanActuator::send(const Command& command) {
  if (!lifecycle_.commandable()) {  // offline, in fault, or between states: nothing goes out
    if (lifecycle_.is(LifecycleState::Offline)) {
      Feedback f = last_;
      f.rejected = f.stale = true;
      return f;
    }
    last_ = poll();
    lifecycle_.observe(health());
    Feedback f = last_;
    f.rejected = true;
    return f;
  }
  last_ = transact(command);
  lifecycle_.observe(health());
  return last_;
}

Feedback CanActuator::read() {
  if (lifecycle_.is(LifecycleState::Offline)) {
    Feedback f = last_;
    f.stale = true;
    return f;
  }
  last_ = poll();
  lifecycle_.observe(health());
  return last_;
}

SensorReading CanSensor::read() {
  SensorReading r = sample();
  if (lifecycle_.is(LifecycleState::Offline)) r.stale = true;
  else lifecycle_.observe(health());
  return r;
}

std::unique_ptr<ActuatorDriver> openCanDriver(const nlohmann::json& config) {
  auto system = CanSystem::open(config);
  if (!system) return nullptr;
  if (system->actuatorDevices().empty()) {
    std::cerr << "can driver: no actuators among the devices (open a CanSystem for sensors only)\n";
    return nullptr;
  }
  CanSystem& s = *system;
  return std::make_unique<CanActuatorDriver>(s, std::move(system));
}

nlohmann::json damiaoCanConfig(const nlohmann::json& config) {
  nlohmann::json out = config;
  out["driver"] = "can";
  out.erase("motors");
  out["devices"] = nlohmann::json::array();
  if (config.contains("motors") && config["motors"].is_array()) {
    for (const auto& m : config["motors"]) {
      nlohmann::json e = m;
      e["protocol"] = "damiao";
      out["devices"].push_back(e);
    }
  }
  return out;
}

void registerCanDrivers() {
  registerBuiltinCanDevices();
  registerDriver("can", openCanDriver);
  registerDriver("damiao_can", [](const nlohmann::json& config) { return openCanDriver(damiaoCanConfig(config)); });
}

}  // namespace motorlab
