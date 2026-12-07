#include "drivers/damiao/damiao_can_driver.h"

#include "drivers/damiao/damiao_can.h"

#include <iostream>

namespace motorlab {

using namespace damiao;

namespace {
const char* stateText(int err) {
  switch (err) {
    case 0x8: return "over-voltage";
    case 0x9: return "under-voltage";
    case 0xA: return "over-current";
    case 0xB: return "MOS over-temperature";
    case 0xC: return "coil over-temperature";
    case 0xD: return "communication lost (the drive's command timeout)";
    case 0xE: return "overload";
    default: return "fault";
  }
}
}  // namespace

std::unique_ptr<CanDevice> makeDamiaoMotor(const nlohmann::json& e, CanNetwork& net) {
  const std::string type_name = e.value("type", "DM4310");
  DM_Motor_Type type;
  if (!motorTypeFromName(type_name, type)) {
    std::cerr << "damiao: unknown motor type \"" << type_name << "\"\n";
    return nullptr;
  }
  return std::make_unique<DamiaoMotor>(e.value("name", "motor"), net, type, e.value("id", 1u), e.value("master", 0x11u),
                                       e.value("reply_timeout", 0.004));
}

DamiaoMotor::DamiaoMotor(const std::string& name, CanNetwork& net, DM_Motor_Type type, uint32_t id, uint32_t master,
                         double reply_timeout)
    : CanActuator(name, net), type_(type), id_(id), master_(master), reply_timeout_(reply_timeout) {}

std::string DamiaoMotor::model() const { return motorTypeName(type_); }

void DamiaoMotor::onFrame(const CanFrame& f) {
  const Reply r = parseReply(f, type_);  // the translation
  if (r.kind == Reply::RegisterReply) {
    if (r.motor != id_) return;  // another motor on the same master id
    reg_rid_ = r.rid, reg_raw_ = r.raw, got_register_ = true;
  } else if (r.kind == Reply::FeedbackReply) {
    if (r.motor != (id_ & 0x0F)) return;
    reply_ = r.feedback;
    reply_.time = f.time;
    got_feedback_ = true;
  }
}

bool DamiaoMotor::exchange(const CanFrame& frame, Await what, double timeout) {
  bool& flag = what == Await::Feedback ? got_feedback_ : got_register_;
  flag = false;
  net_.send(frame);
  const bool got = net_.waitUntil([&] { return flag; }, timeout < 0 ? reply_timeout_ : timeout);
  if (what == Await::Feedback) answered_ = got;
  return got;
}

// ---- flow steps ----
bool DamiaoMotor::probe(std::string& why) {
  if (!exchange(refreshFrame(id_), Await::Feedback, std::max(reply_timeout_, 0.01))) {
    why = "motor id " + std::to_string(id_) + " does not answer on master id " + std::to_string(master_);
    return false;
  }
  return true;
}

bool DamiaoMotor::configure(std::string&) {
  if (const auto m = readRaw(CTRL_MODE)) mode_ = int(*m);  // the mode it is in (else learned on the first switch)
  return true;
}

bool DamiaoMotor::start(std::string& why) {
  exchange(specialFrame(id_, CMD_ENABLE), Await::Feedback, 0.1);
  if (!answered_ || !reply_.enabled) {
    why = answered_ ? std::string("the motor stays disabled (state ") + std::to_string(reply_.error) + ")" : "no reply";
    return false;
  }
  return true;
}

void DamiaoMotor::stop() { exchange(specialFrame(id_, CMD_DISABLE), Await::Feedback, 0.1); }

bool DamiaoMotor::clearFault(std::string& why) {
  exchange(specialFrame(id_, CMD_CLEAR_ERROR), Await::Feedback, 0.1);
  if (!answered_ || reply_.error >= 0x8) {
    why = answered_ ? std::string("still ") + stateText(reply_.error) : "no reply";
    return false;
  }
  return true;
}

Health DamiaoMotor::health() {
  Health h;
  h.present = answered_;
  h.error = reply_.error >= 0x8 ? reply_.error : 0;
  h.fault = h.error != 0;
  h.output_on = reply_.enabled;
  if (h.fault) h.what = stateText(reply_.error);
  return h;
}

// ---- exchanges ----
std::optional<uint32_t> DamiaoMotor::readRaw(uint8_t rid) {
  for (int attempt = 0; attempt < 3; ++attempt) {
    if (exchange(readRegisterFrame(id_, rid), Await::Register, 0.05) && reg_rid_ == rid) return reg_raw_;
  }
  return std::nullopt;
}

bool DamiaoMotor::writeRaw(uint8_t rid, uint32_t raw) {
  for (int attempt = 0; attempt < 3; ++attempt) {
    exchange(writeRegisterFrame(id_, rid, raw), Await::Register, 0.05);
    const auto back = readRaw(rid);
    if (back && *back == raw) return true;
  }
  return false;
}

// The mode register written and read back (the drive is enabled again after the switch)
bool DamiaoMotor::switchMode(Control_Mode mode) {
  if (mode_ == mode) return true;
  if (writeRaw(CTRL_MODE, uint32_t(mode))) {
    mode_ = mode;
    if (lifecycle_.operational()) exchange(specialFrame(id_, CMD_ENABLE), Await::Feedback, 0.05);
    return true;
  }
  std::cerr << "damiao: " << name_ << " did not switch to mode " << mode << '\n';
  mode_ = -1;
  return false;
}

Feedback DamiaoMotor::transact(const Command& c) {
  const Control_Mode mode = damiao::dmMode(c);
  if (!switchMode(mode)) {  // never a command in a mode the drive is not in
    Feedback f = poll();
    f.rejected = true;
    return f;
  }
  exchange(commandFrame(id_, type_, mode, c), Await::Feedback);  // the translation: Command -> frame
  Feedback f = reply_;
  f.stale = !answered_;
  return f;
}

Feedback DamiaoMotor::poll() {
  exchange(refreshFrame(id_), Await::Feedback, std::max(reply_timeout_, 0.01));
  Feedback f = reply_;
  f.stale = !answered_;
  return f;
}

std::optional<double> DamiaoMotor::readRegister(int rid) {
  const auto raw = readRaw(uint8_t(rid));
  if (!raw) return std::nullopt;
  return registerValue(uint8_t(rid), *raw);
}

bool DamiaoMotor::writeRegister(int rid, double value) {
  const bool ok = writeRaw(uint8_t(rid), registerRaw(uint8_t(rid), value));
  if (ok && rid == CTRL_MODE) mode_ = int(value);
  return ok;
}

bool DamiaoMotor::saveRegisters() { return exchange(saveRegistersFrame(id_), Await::Register, 0.2); }

bool DamiaoMotor::setZero() { return exchange(specialFrame(id_, CMD_ZERO), Await::Feedback, 0.1); }

}  // namespace motorlab
