#include "drivers/canopen/cia402_profile.h"

#include <cmath>
#include <iostream>
#include <mutex>

namespace motorlab::cia402 {

using canopen::PdoEntry;

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr double kDefaultCountsPerRad = 65536.0 / (2 * kPi);

std::map<std::string, ProfileFactory>& registry() {
  static std::map<std::string, ProfileFactory> r;
  return r;
}
std::mutex& registryMutex() {
  static std::mutex m;
  return m;
}
void registerBuiltins() {
  static const bool done = [] {
    registry()["cia402"] = [](const nlohmann::json& c) { return std::make_unique<StandardCia402>(c); };
    registry()["dm_canopen"] = [](const nlohmann::json& c) { return std::make_unique<DmCanopen>(c); };
    return true;
  }();
  (void)done;
}
}  // namespace

void registerCia402Profile(const std::string& name, ProfileFactory factory) {
  std::lock_guard<std::mutex> lock(registryMutex());
  registerBuiltins();
  registry()[name] = std::move(factory);
}

std::vector<std::string> registeredCia402Profiles() {
  std::lock_guard<std::mutex> lock(registryMutex());
  registerBuiltins();
  std::vector<std::string> out;
  for (const auto& [n, _] : registry()) out.push_back(n);
  return out;
}

std::unique_ptr<Cia402Profile> makeCia402Profile(const nlohmann::json& config) {
  ProfileFactory factory;
  const std::string name = config.value("profile", std::string("cia402"));
  {
    std::lock_guard<std::mutex> lock(registryMutex());
    registerBuiltins();
    const auto it = registry().find(name);
    if (it != registry().end()) factory = it->second;
  }
  if (!factory) {
    std::cerr << "cia402: unknown profile \"" << name << "\" (known:";
    for (const auto& n : registeredCia402Profiles()) std::cerr << ' ' << n;
    std::cerr << ")\n";
    return nullptr;
  }
  auto p = factory(config);
  if (config.contains("rated_torque") && config["rated_torque"].is_number() && config.value("rated_torque", 0.0) > 0) {
    p->setRatedTorque(config.value("rated_torque", 1.0));
  }
  return p;
}

// ================================================================ standard CiA 402
StandardCia402::StandardCia402(const nlohmann::json& c)
    : position_(c.value("counts_per_rad", kDefaultCountsPerRad), 32, true),
      velocity_(c.value("velocity_per_rad_s", c.value("counts_per_rad", kDefaultCountsPerRad)), 32, true),
      torque_(1000.0, 16, true),
      max_torque_(1000.0, 16, false) {}

void StandardCia402::setRatedTorque(double nm) {
  rated_torque_ = nm > 0 ? nm : 1.0;
  torque_ = canopen::ScaledInt(1000.0 / rated_torque_, 16, true);       // per mille of the rated torque
  max_torque_ = canopen::ScaledInt(1000.0 / rated_torque_, 16, false);
}

int StandardCia402::modeFor(const Command& c) const {
  switch (c.mode) {
    case Mode::Torque:
    case Mode::Impedance: return CYCLIC_TORQUE;
    case Mode::VelocityDirect: return CYCLIC_VELOCITY;
    case Mode::Velocity: return PROFILE_VELOCITY_MODE;
    case Mode::PositionDirect: return CYCLIC_POSITION;
    case Mode::PositionProfile: return PROFILE_POSITION;
  }
  return CYCLIC_TORQUE;
}

std::vector<int> StandardCia402::modes() const {
  return {PROFILE_POSITION, PROFILE_VELOCITY_MODE, CYCLIC_POSITION, CYCLIC_VELOCITY, CYCLIC_TORQUE};
}

Targets StandardCia402::targets(const Command& c, int mode, double tau) const {
  Targets t;
  switch (mode) {
    case CYCLIC_TORQUE: t.torque = tau; break;
    case CYCLIC_VELOCITY:
    case PROFILE_VELOCITY_MODE: t.velocity = c.velocity; break;
    case CYCLIC_POSITION: t.position = c.position; break;
    case PROFILE_POSITION:
      t.position = c.position;
      t.profile_velocity = std::abs(c.velocity);
      break;
    default: break;
  }
  return t;
}

Command StandardCia402::interpret(int mode, double position, double velocity, double torque, double max_torque,
                                  double profile_velocity) const {
  Command c;
  c.torque_limit = max_torque;
  switch (mode) {
    case CYCLIC_TORQUE: c.mode = Mode::Torque, c.torque = torque; break;
    case CYCLIC_VELOCITY: c.mode = Mode::VelocityDirect, c.velocity = velocity; break;
    case PROFILE_VELOCITY_MODE: c.mode = Mode::Velocity, c.velocity = velocity; break;
    case CYCLIC_POSITION: c.mode = Mode::PositionDirect, c.position = position; break;
    case PROFILE_POSITION: c.mode = Mode::PositionProfile, c.position = position, c.velocity = profile_velocity; break;
    default: c.mode = Mode::Torque; break;
  }
  return c;
}

std::vector<PdoEntry> StandardCia402::rpdo(int n) const {
  switch (n) {
    case 1: return {{CONTROLWORD, 0, 16}, {TARGET_POSITION, 0, 32}};
    case 2: return {{CONTROLWORD, 0, 16}, {TARGET_VELOCITY, 0, 32}};
    case 3: return {{CONTROLWORD, 0, 16}, {TARGET_TORQUE, 0, 16}};
    default: return {};
  }
}

std::vector<PdoEntry> StandardCia402::tpdo(int n) const {
  switch (n) {
    case 1: return {{STATUSWORD, 0, 16}, {POSITION_ACTUAL, 0, 32}};
    case 2: return {{VELOCITY_ACTUAL, 0, 32}, {TORQUE_ACTUAL, 0, 16}, {MODES_DISPLAY, 0, 8}};
    default: return {};
  }
}

std::vector<int> StandardCia402::rpdosFor(int mode) const {
  switch (mode) {
    case CYCLIC_TORQUE: return {3};
    case CYCLIC_VELOCITY:
    case PROFILE_VELOCITY_MODE: return {2};
    default: return {1};
  }
}

// ================================================================ Damiao CANopen firmware
DmCanopen::DmCanopen(const nlohmann::json& c) : default_speed_(c.value("default_speed", 5.0)) { rated_torque_ = 3.0; }

int DmCanopen::modeFor(const Command& c) const {
  const bool limited = std::isfinite(c.torque_limit);
  switch (c.mode) {
    case Mode::Torque:
    case Mode::Impedance: return TORQUE;
    case Mode::Velocity:
    case Mode::VelocityDirect: return limited ? VELOCITY_TORQUE : VELOCITY;
    case Mode::PositionProfile:
    case Mode::PositionDirect: return limited ? POSITION_SPEED_TORQUE : POSITION_SPEED;
  }
  return TORQUE;
}

std::string DmCanopen::modeName(int mode) const {
  switch (mode) {
    case POSITION: return "position";
    case POSITION_SPEED: return "position + speed";
    case POSITION_SPEED_TORQUE: return "position + speed + torque";
    case VELOCITY: return "velocity";
    case VELOCITY_TORQUE: return "velocity + torque";
    case TORQUE: return "torque";
  }
  return "none";
}

Targets DmCanopen::targets(const Command& c, int mode, double tau) const {
  Targets t;
  const double speed = std::abs(c.velocity) > 0 ? std::abs(c.velocity) : default_speed_;
  switch (mode) {
    case TORQUE: t.torque = tau; break;
    case VELOCITY: t.velocity = c.velocity; break;
    case VELOCITY_TORQUE: t.velocity = c.velocity, t.torque = c.torque_limit; break;
    case POSITION: t.position = c.position; break;
    case POSITION_SPEED: t.position = c.position, t.velocity = speed; break;
    case POSITION_SPEED_TORQUE: t.position = c.position, t.velocity = speed, t.torque = c.torque_limit; break;
    default: break;
  }
  return t;
}

Command DmCanopen::interpret(int mode, double position, double velocity, double torque, double max_torque,
                             double) const {
  Command c;
  c.torque_limit = max_torque;
  switch (mode) {
    case TORQUE: c.mode = Mode::Torque, c.torque = torque; break;
    case VELOCITY: c.mode = Mode::Velocity, c.velocity = velocity; break;
    case VELOCITY_TORQUE: c.mode = Mode::Velocity, c.velocity = velocity, c.torque_limit = std::abs(torque); break;
    case POSITION: c.mode = Mode::PositionProfile, c.position = position, c.velocity = default_speed_; break;
    case POSITION_SPEED: c.mode = Mode::PositionProfile, c.position = position, c.velocity = std::abs(velocity); break;
    case POSITION_SPEED_TORQUE:
      c.mode = Mode::PositionProfile, c.position = position, c.velocity = std::abs(velocity);
      c.torque_limit = std::abs(torque);
      break;
    default: c.mode = Mode::Torque; break;
  }
  return c;
}

std::vector<PdoEntry> DmCanopen::rpdo(int n) const {  // the factory mapping (dm_slave.eds)
  switch (n) {
    case 1: return {{CONTROLWORD, 0, 16}, {MODES, 0, 16}, {TARGET_TORQUE, 0, 32}};
    case 2: return {{TARGET_VELOCITY, 0, 32}, {TARGET_POSITION, 0, 32}};
    default: return {};
  }
}

std::vector<PdoEntry> DmCanopen::tpdo(int n) const {
  switch (n) {
    case 1: return {{STATUSWORD, 0, 16}, {MODES_DISPLAY, 0, 16}, {TORQUE_ACTUAL, 0, 32}};
    case 2: return {{VELOCITY_ACTUAL, 0, 32}, {POSITION_ACTUAL, 0, 32}};
    default: return {};
  }
}

std::vector<int> DmCanopen::rpdosFor(int mode) const {
  // the targets first, then the controlword and mode (RPDO1), which make them act together
  return mode == TORQUE ? std::vector<int>{1} : std::vector<int>{2, 1};
}

std::vector<Setting> DmCanopen::setup(const nlohmann::json& config) const {
  // the torque ramp (N m per ...; factory 1.0) would slow a torque loop run from the host
  return {{0x6087, 0, uint32_t(f32_.encode(config.value("torque_ramp", 1000.0))), 4}};
}

std::vector<SimObject> DmCanopen::simulatedObjects() const {
  return {
      {0x2002, 3, uint32_t(f32_.encode(rated_torque_)), 4, false},  // rated torque
      {0x2002, 0x0E, 10, 4, false},                                   // gear ratio
      {0x200A, 1, uint32_t(f32_.encode(30.0)), 4, false},             // MOS temperature
      {0x200A, 2, uint32_t(f32_.encode(30.0)), 4, false},             // motor temperature
      {0x200B, 1, 0, 4, true},                                        // clear error
      {0x200B, 2, 0, 4, true},                                        // save zero
      {0x6087, 0, uint32_t(f32_.encode(1.0)), 4, true},               // torque ramp
      {0x6080, 0, uint32_t(f32_.encode(600.0)), 4, true},             // max speed
  };
}

}  // namespace motorlab::cia402
