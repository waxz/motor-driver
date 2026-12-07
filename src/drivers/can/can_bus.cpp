#include "drivers/can/can_bus.h"

#include <iostream>
#include <map>
#include <mutex>

namespace motorlab {

namespace {
std::map<std::string, CanBusFactory>& registry() {
  static std::map<std::string, CanBusFactory> r;
  return r;
}
std::mutex& registryMutex() {
  static std::mutex m;
  return m;
}
}  // namespace

std::string findCanPlugin(const std::string& name, std::vector<std::string>& tried);              // can_bus_plugin.cpp
std::unique_ptr<CanBus> openPluginCanBus(const std::string& path, const nlohmann::json& config);  // can_bus_plugin.cpp

const char* canHealthName(CanBusState::Health health) {
  switch (health) {
    case CanBusState::Active: return "error-active";
    case CanBusState::Warning: return "error-warning";
    case CanBusState::Passive: return "error-passive";
    case CanBusState::BusOff: return "bus-off";
    case CanBusState::Unknown: break;
  }
  return "unknown";
}

void registerCanBus(const std::string& name, CanBusFactory factory) {
  std::lock_guard<std::mutex> lock(registryMutex());
  registry()[name] = std::move(factory);
}

std::vector<std::string> registeredCanBuses() {
  std::lock_guard<std::mutex> lock(registryMutex());
  std::vector<std::string> out;
  for (const auto& [name, _] : registry()) out.push_back(name);
  return out;
}

std::unique_ptr<CanBus> openCanBus(const nlohmann::json& config) {
  const std::string name = config.value("bus", "");
  CanBusFactory factory;
  {
    std::lock_guard<std::mutex> lock(registryMutex());
    const auto it = registry().find(name);
    if (it != registry().end()) factory = it->second;
  }
  if (config.contains("library") && config["library"].is_string()) {  // an adapter named by its path
    return openPluginCanBus(config["library"].get<std::string>(), config);
  }
  if (factory) return factory(config);
  // Not built in: an adapter plugin motorlab_can_<name> (can_bus_plugin.h)
  std::vector<std::string> tried;
  const std::string path = name.empty() ? std::string() : findCanPlugin(name, tried);
  if (!path.empty()) return openPluginCanBus(path, config);
  std::cerr << "can: unknown bus \"" << name << "\" (registered:";
  for (const auto& n : registeredCanBuses()) std::cerr << ' ' << n;
  std::cerr << "; no adapter motorlab_can_" << name << " in:";
  for (const auto& d : tried) std::cerr << ' ' << d;
  std::cerr << " - set MOTORLAB_CAN_PLUGIN_PATH or \"library\")\n";
  return nullptr;
}

}  // namespace motorlab
