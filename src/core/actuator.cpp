#include "actuator.h"

#include <nlohmann/json.hpp>

#include <filesystem>
#include <fstream>
#include <iostream>
#include <map>
#include <mutex>

namespace motorlab {

namespace {

std::map<std::string, DriverFactory>& registry() {
  static std::map<std::string, DriverFactory> factories;
  return factories;
}

std::mutex& registryMutex() {
  static std::mutex mutex;
  return mutex;
}

}  // namespace

void registerDriver(const std::string& name, DriverFactory factory) {
  std::lock_guard<std::mutex> lock(registryMutex());
  registry()[name] = std::move(factory);
}

std::vector<std::string> registeredDrivers() {
  std::lock_guard<std::mutex> lock(registryMutex());
  std::vector<std::string> names;
  for (const auto& [name, factory] : registry()) {
    names.push_back(name);
  }
  return names;
}

std::unique_ptr<ActuatorDriver> openDriver(const nlohmann::json& config) {
  if (!config.is_object() || !config.contains("driver") || !config["driver"].is_string()) {
    std::cerr << "motorlab: driver config needs \"driver\": name\n";
    return nullptr;
  }
  const std::string name = config["driver"].get<std::string>();
  DriverFactory factory;
  {
    std::lock_guard<std::mutex> lock(registryMutex());
    auto it = registry().find(name);
    if (it != registry().end()) {
      factory = it->second;
    }
  }
  if (!factory) {
    std::cerr << "motorlab: no driver \"" << name << "\" in this build (available:";
    for (const std::string& n : registeredDrivers()) std::cerr << ' ' << n;
    std::cerr << ")\n";
    return nullptr;
  }
  return factory(config);
}

std::unique_ptr<ActuatorDriver> openDriverFile(const std::string& path) {
  std::ifstream in(path);
  if (!in) {
    std::cerr << "Cannot read " << path << '\n';
    return nullptr;
  }
  nlohmann::json config = nlohmann::json::parse(in, nullptr, /*allow_exceptions=*/false);
  if (config.is_discarded()) {
    std::cerr << "Not JSON: " << path << '\n';
    return nullptr;
  }
  // A relative model file ("model": "fitted.json", or an inline model's "base") is found next to
  // the config file, wherever the program runs from
  const std::filesystem::path dir = std::filesystem::path(path).parent_path();
  auto beside = [&](nlohmann::json& spec) {
    if (!spec.is_string()) return;
    const std::string name = spec.get<std::string>();
    const std::filesystem::path file(name);
    if (file.extension() == ".json" && file.is_relative() && std::filesystem::exists(dir / file)) {
      spec = (dir / file).string();
    }
  };
  if (config.contains("motors") && config["motors"].is_array()) {
    for (nlohmann::json& motor : config["motors"]) {
      if (!motor.contains("model")) continue;
      nlohmann::json& model = motor["model"];
      if (model.is_object() && model.contains("base")) {
        beside(model["base"]);
      } else {
        beside(model);
      }
    }
  }
  return openDriver(config);
}

}  // namespace motorlab
