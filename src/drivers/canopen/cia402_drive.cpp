#include "drivers/canopen/cia402_drive.h"

#include <algorithm>
#include <cmath>
#include <iostream>

namespace motorlab {

using namespace canopen;
using namespace cia402;

std::unique_ptr<CanDevice> makeCia402Drive(const nlohmann::json& e, CanNetwork& net) {
  const int node = e.value("node", 0);
  if (node < 1 || node > 127) {
    std::cerr << "cia402: \"node\" must be 1..127\n";
    return nullptr;
  }
  auto profile = makeCia402Profile(e);
  if (!profile) return nullptr;
  return std::make_unique<Cia402Drive>(e.value("name", "drive"), net, e, std::move(profile));
}

Cia402Drive::Cia402Drive(const std::string& name, CanNetwork& net, const nlohmann::json& c,
                         std::unique_ptr<Cia402Profile> profile)
    : CanActuator(name, net),
      node_(net, uint8_t(c.value("node", 1)), c.value("sdo_timeout", 0.05)),
      config_(c),
      profile_(std::move(profile)),
      direction_(c.value("direction", 1.0) < 0 ? -1.0 : 1.0),
      profile_acceleration_(c.value("profile_acceleration", 20.0)),
      sync_(c.value("sync", true)),
      heartbeat_ms_(c.value("heartbeat_ms", 100)),
      reply_timeout_(c.value("reply_timeout", 0.005)) {
  if (c.contains("model") && c["model"].is_string()) model_ = c["model"].get<std::string>();
}

// ---------------------------------------------------------------- flow steps
bool Cia402Drive::probe(std::string& why) {
  const auto type = node_.read(0x1000, 0);
  if (!type) {
    why = "node " + std::to_string(node_.node()) + " does not answer: " + node_.lastError();
    return false;
  }
  if (*type != profile_->deviceType() && (*type & 0xFFFF) != 402) {
    char buf[96];
    std::snprintf(buf, sizeof buf, "device type 0x%X (profile %s expects 0x%X)", *type, profile_->name().c_str(),
                  profile_->deviceType());
    why = buf;  // a note, not a failure: many drives report something else
  }
  if (!config_.contains("model")) {
    if (const auto s = node_.readString(0x1008, 0); s && !s->empty()) model_ = *s;
  }
  if (!config_.contains("rated_torque")) {
    if (const auto obj = profile_->ratedTorqueObject()) {
      if (const auto raw = node_.read(obj->first, obj->second); raw && profile_->decodeRatedTorque(*raw) > 0) {
        profile_->setRatedTorque(profile_->decodeRatedTorque(*raw));
      }
    }
  }
  return true;
}

bool Cia402Drive::configure(std::string& why) {
  node_.nmt(NmtCommand::PreOperational);
  const uint8_t tx = sync_ ? 1 : 255;
  pdo_ok_ = true;
  for (int n = 1; n <= 4 && pdo_ok_; ++n) {
    const auto r = profile_->rpdo(n), t = profile_->tpdo(n);
    if (profile_->factoryMapped()) {  // the drive's own mapping: switch the PDOs on, set the transmission
      if (!r.empty()) pdo_ok_ = node_.enableRpdo(n, r);
      if (pdo_ok_ && !t.empty()) pdo_ok_ = node_.enableTpdo(n, t, tx);
    } else {                          // map them
      if (!r.empty()) pdo_ok_ = node_.configureRpdo(n, r);
      if (pdo_ok_ && !t.empty()) pdo_ok_ = node_.configureTpdo(n, t, tx);
    }
  }
  if (!pdo_ok_) {
    why = "PDOs: " + node_.lastError();
    return false;
  }
  for (const Setting& s : profile_->setup(config_)) {
    if (!node_.write(s.index, s.sub, s.raw, s.size)) std::cerr << "cia402: " << name_ << ": " << node_.lastError() << '\n';
  }
  if (heartbeat_ms_ > 0 && node_.write(0x1017, 0, uint32_t(heartbeat_ms_), 2)) {
    node_.setHeartbeatTimeout(3.0 * heartbeat_ms_ / 1000.0);
  }
  const auto& acc = profile_->acceleration();
  node_.write(PROFILE_ACCELERATION, 0, uint32_t(acc.encode(profile_acceleration_)), acc.bytes());
  node_.write(PROFILE_DECELERATION, 0, uint32_t(acc.encode(profile_acceleration_)), acc.bytes());
  node_.nmt(NmtCommand::Start);
  if (const auto m = node_.readSigned(MODES_DISPLAY, 0, profile_->modeBits())) op_mode_ = int(*m);
  if (!refreshFromSdo()) {
    why = "no state over SDO: " + node_.lastError();
    return false;
  }
  return true;
}

bool Cia402Drive::walk(uint16_t cw, State target, std::string& why) {
  if (!node_.write(CONTROLWORD, 0, cw, 2)) {
    why = node_.lastError();
    return false;
  }
  const double deadline = net_.now() + 0.3;
  while (net_.now() < deadline) {
    if (const auto sw = node_.read(STATUSWORD, 0)) {
      statusword_ = uint16_t(*sw);
      if (decode(statusword_) == target) return true;
      if (decode(statusword_) == State::Fault) break;
    }
  }
  why = std::string("the drive went to \"") + stateName(state()) + "\", not \"" + stateName(target) + "\"";
  return false;
}

bool Cia402Drive::start(std::string& why) {
  refreshFromSdo();
  // the targets at the present state, so enabling does not jump
  if (const auto q = node_.read(POSITION_ACTUAL, 0)) node_.write(TARGET_POSITION, 0, *q, 4);
  node_.write(TARGET_VELOCITY, 0, uint32_t(profile_->velocity().encode(0.0)), profile_->velocity().bytes());
  node_.write(TARGET_TORQUE, 0, uint32_t(profile_->torque().encode(0.0)), profile_->torque().bytes());
  last_target_ = ~0ull;
  if (state() == State::OperationEnabled) return true;
  if (state() != State::ReadyToSwitchOn && state() != State::SwitchedOn && !walk(CW_SHUTDOWN, State::ReadyToSwitchOn, why)) {
    return false;
  }
  if (state() != State::SwitchedOn && !walk(CW_SWITCH_ON, State::SwitchedOn, why)) return false;
  return walk(CW_ENABLE_OPERATION, State::OperationEnabled, why);
}

void Cia402Drive::stop() {
  node_.write(CONTROLWORD, 0, CW_SHUTDOWN, 2);  // power stage off: ready to switch on
  if (const auto sw = node_.read(STATUSWORD, 0)) statusword_ = uint16_t(*sw);
}

bool Cia402Drive::clearFault(std::string& why) {
  node_.write(CONTROLWORD, 0, 0, 2);  // the reset acts on the rising edge of bit 7
  if (!walk(CW_FAULT_RESET, State::SwitchOnDisabled, why)) return false;
  error_code_ = 0;
  return true;
}

void Cia402Drive::shutdown() { node_.nmt(NmtCommand::PreOperational); }

Health Cia402Drive::health() {
  Health h;
  const State s = state();
  h.present = answered_ && !node_.heartbeatLost();
  h.fault = s == State::Fault || s == State::FaultReactionActive;
  if (h.fault && error_code_ == 0) {  // the drive's code, once
    if (const auto e = node_.read(ERROR_CODE, 0)) error_code_ = uint16_t(*e);
    if (error_code_ == 0) error_code_ = 0xFFFF;
  }
  h.error = h.fault ? error_code_ : 0;
  if (h.fault) h.what = "drive fault 0x" + [&] { char b[8]; std::snprintf(b, sizeof b, "%04X", error_code_); return std::string(b); }() + " (" + emergencyText(error_code_) + ")";
  h.output_on = s == State::OperationEnabled;
  return h;
}

bool Cia402Drive::quickStop() { return node_.write(CONTROLWORD, 0, CW_QUICK_STOP, 2); }

void Cia402Drive::setZero() { zero_ += read().position; }

// ---------------------------------------------------------------- exchanges
void Cia402Drive::writeIfChanged(uint16_t index, uint8_t sub, uint64_t raw, int size, uint64_t& cache) {
  if (cache == raw) return;
  if (node_.write(index, sub, uint32_t(raw), size)) cache = raw;
}

bool Cia402Drive::refreshFromSdo() {
  const auto sw = node_.read(STATUSWORD, 0);
  answered_ = sw.has_value();
  if (!sw) return false;
  statusword_ = uint16_t(*sw);
  const auto q = node_.read(POSITION_ACTUAL, 0), v = node_.read(VELOCITY_ACTUAL, 0), t = node_.read(TORQUE_ACTUAL, 0);
  if (q) state_.position = direction_ * profile_->position().decode(*q) - zero_;
  if (v) state_.velocity = direction_ * profile_->velocity().decode(*v);
  if (t) state_.torque = direction_ * profile_->torque().decode(*t);
  state_.time = net_.now();
  return q && v && t;
}

bool Cia402Drive::switchMode(int mode) {
  if (op_mode_ == mode || profile_->modeInPdo()) return true;  // a mode in the RPDO switches with the command
  const int bytes = profile_->modeBits() / 8;
  if (node_.write(MODES, 0, uint32_t(mode) & (bytes == 1 ? 0xFFu : 0xFFFFu), bytes)) {
    const double deadline = net_.now() + 0.2;
    while (net_.now() < deadline) {
      const auto m = node_.readSigned(MODES_DISPLAY, 0, profile_->modeBits());
      if (m && *m == mode) {
        op_mode_ = mode;
        last_target_ = ~0ull;
        return true;
      }
    }
  }
  std::cerr << "cia402: " << name_ << " did not switch to " << profile_->modeName(mode) << ": " << node_.lastError() << '\n';
  op_mode_ = -1;
  return false;
}

bool Cia402Drive::exchange() {
  const uint64_t n1 = node_.tpdoCount(1), n2 = node_.tpdoCount(2);
  if (sync_) net_.send(syncFrame());
  answered_ = sync_ ? net_.waitUntil([&] { return node_.tpdoCount(1) > n1 && node_.tpdoCount(2) > n2; }, reply_timeout_)
                    : net_.waitUntil([&] { return node_.tpdoCount(1) > n1; }, reply_timeout_);
  return answered_;
}

void Cia402Drive::decodeTpdos(bool fresh) {
  if (!fresh) return;
  const auto value = [&](uint16_t index) { return node_.pdoValue(index, 0); };
  if (const auto sw = value(STATUSWORD)) statusword_ = uint16_t(*sw);
  if (const auto q = value(POSITION_ACTUAL)) state_.position = direction_ * profile_->position().decode(*q) - zero_;
  if (const auto v = value(VELOCITY_ACTUAL)) state_.velocity = direction_ * profile_->velocity().decode(*v);
  if (const auto t = value(TORQUE_ACTUAL)) state_.torque = direction_ * profile_->torque().decode(*t);
  if (const auto m = node_.pdoSigned(MODES_DISPLAY, 0)) op_mode_ = int(*m);
  state_.time = node_.tpdoTime(1);
}

Feedback Cia402Drive::current(bool fresh) {
  decodeTpdos(fresh);
  Feedback f = state_;
  const State s = state();
  f.enabled = s == State::OperationEnabled;
  f.error = (s == State::Fault || s == State::FaultReactionActive) ? health().error : 0;
  f.timed_out = node_.heartbeatLost();
  f.stale = !fresh;
  return f;
}

Feedback Cia402Drive::transact(const Command& in) {
  // to the drive's frame: direction and zero, then the profile's mode, targets and encoding
  Command c = in;
  c.position = direction_ * (in.position + zero_);
  c.velocity = direction_ * in.velocity;
  c.torque = direction_ * in.torque;
  const int mode = profile_->modeFor(c);
  if (!switchMode(mode)) {
    Feedback f = poll();
    f.rejected = true;
    return f;
  }
  if (std::isfinite(c.torque_limit)) {
    const auto& mt = profile_->maxTorque();
    writeIfChanged(MAX_TORQUE, 0, mt.encode(c.torque_limit), mt.bytes(), cached_max_torque_);
  }
  double tau = c.torque;
  if (profile_->hostTorque(mode) && in.mode == Mode::Impedance) {  // MIT on the host, drive side units
    tau += direction_ * (in.kp * (in.position - state_.position) + in.kd * (in.velocity - state_.velocity));
  }
  if (std::isfinite(c.torque_limit)) tau = std::clamp(tau, -c.torque_limit, c.torque_limit);
  const Targets t = profile_->targets(c, mode, tau);
  if (t.profile_velocity) {
    const auto& pv = profile_->profileVelocity();
    writeIfChanged(PROFILE_VELOCITY, 0, pv.encode(*t.profile_velocity), pv.bytes(), cached_profile_velocity_);
  }
  // every object a command can carry, encoded; each RPDO takes the ones it maps
  std::map<uint32_t, uint64_t> objects;
  const uint64_t position = profile_->position().encode(t.position.value_or(0.0));
  const bool fresh_target = t.position && position != last_target_;
  if (t.position) last_target_ = position;
  uint16_t cw = lifecycle_.operational() || lifecycle_.is(LifecycleState::Starting) ? CW_ENABLE_OPERATION : CW_SHUTDOWN;
  if (profile_->setpointHandshake(mode) && cw == CW_ENABLE_OPERATION) {
    cw |= CW_CHANGE_IMMEDIATELY | (fresh_target ? CW_NEW_SETPOINT : 0);  // a rising edge starts the move
  }
  objects[objectKey(CONTROLWORD, 0)] = cw;
  objects[objectKey(MODES, 0)] = uint64_t(mode) & ((1ull << profile_->modeBits()) - 1);
  objects[objectKey(TARGET_POSITION, 0)] = position;
  objects[objectKey(TARGET_VELOCITY, 0)] = profile_->velocity().encode(t.velocity.value_or(0.0));
  objects[objectKey(TARGET_TORQUE, 0)] = profile_->torque().encode(t.torque.value_or(0.0));
  for (int n : profile_->rpdosFor(mode)) {
    std::vector<uint64_t> values;
    for (const PdoEntry& e : profile_->rpdo(n)) values.push_back(objects[objectKey(e.index, e.sub)]);
    node_.sendRpdo(n, values);
  }
  return current(exchange());
}

Feedback Cia402Drive::poll() {
  if (node_.state() == NmtState::Operational && pdo_ok_ && exchange()) return current(true);
  const bool ok = refreshFromSdo();  // not operational, or no PDO came: ask directly
  Feedback f = current(false);
  f.stale = !ok;
  return f;
}

}  // namespace motorlab
