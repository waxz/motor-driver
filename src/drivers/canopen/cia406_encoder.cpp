#include "drivers/canopen/cia406_encoder.h"

#include <cmath>
#include <iostream>

namespace motorlab {

using namespace canopen;

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr uint16_t POSITION_VALUE = 0x6004, RESOLUTION = 0x6001, TOTAL_RANGE = 0x6002, SPEED_VALUE = 0x6030;
}  // namespace

std::unique_ptr<CanDevice> makeCia406Encoder(const nlohmann::json& e, CanNetwork& net) {
  const int node = e.value("node", 0);
  if (node < 1 || node > 127) {
    std::cerr << "cia406: \"node\" must be 1..127\n";
    return nullptr;
  }
  return std::make_unique<Cia406Encoder>(e.value("name", "encoder"), net, e);
}

Cia406Encoder::Cia406Encoder(const std::string& name, CanNetwork& net, const nlohmann::json& c)
    : CanSensor(name, net),
      node_(net, uint8_t(c.value("node", 1)), c.value("sdo_timeout", 0.05)),
      config_(c),
      counts_per_rev_(c.value("counts_per_rev", 0.0)),
      range_(c.value("range", 0.0)),
      direction_(c.value("direction", 1.0) < 0 ? -1.0 : 1.0),
      offset_(c.value("offset", 0.0)),
      velocity_per_rad_s_(c.value("velocity_per_rad_s", 0.0)),
      timer_(c.value("tpdo", std::string("timer")) != "sync"),
      send_sync_(c.value("send_sync", true)),
      speed_object_(c.value("speed_object", false)),
      configure_pdo_(c.value("configure_pdo", true)),
      period_ms_(c.value("period_ms", 2)),
      heartbeat_ms_(c.value("heartbeat_ms", 100)),
      reply_timeout_(c.value("reply_timeout", 0.005)) {
  if (c.contains("model") && c["model"].is_string()) model_ = c["model"].get<std::string>();
}

bool Cia406Encoder::probe(std::string& why) {
  const auto type = node_.read(0x1000, 0);
  if (!type) {
    why = "node " + std::to_string(node_.node()) + " does not answer: " + node_.lastError();
    return false;
  }
  if ((*type & 0xFFFF) != 406) {
    std::cerr << "cia406: " << name_ << ": device type 0x" << std::hex << *type << std::dec
              << " is not a CiA 406 encoder (continuing)\n";
  }
  if (!config_.contains("model")) {
    if (const auto s = node_.readString(0x1008, 0); s && !s->empty()) model_ = *s;
  }
  if (counts_per_rev_ <= 0.0) {
    const auto r = node_.read(RESOLUTION, 0);
    counts_per_rev_ = r && *r > 0 ? double(*r) : 4096.0;
    if (!r) std::cerr << "cia406: " << name_ << ": no resolution (0x6001), assuming 4096 counts per revolution\n";
  }
  if (range_ <= 0.0) {
    const auto r = node_.read(TOTAL_RANGE, 0);
    range_ = r && *r > 0 ? double(*r) : 4294967296.0;
  }
  if (velocity_per_rad_s_ <= 0.0) velocity_per_rad_s_ = counts_per_rev_ / (2 * kPi);
  return true;
}

bool Cia406Encoder::configure(std::string& why) {
  node_.nmt(NmtCommand::PreOperational);
  std::vector<PdoEntry> map = {{POSITION_VALUE, 0, 32}};
  if (speed_object_) map.push_back({SPEED_VALUE, 1, 16});
  if (configure_pdo_) {
    if (!node_.configureTpdo(1, map, timer_ ? 254 : 1, timer_ ? uint16_t(period_ms_) : 0)) {
      why = "TPDO1: " + node_.lastError();
      return false;
    }
  } else {
    node_.useTpdo(1, map);
  }
  if (heartbeat_ms_ > 0 && node_.write(0x1017, 0, uint32_t(heartbeat_ms_), 2)) {
    node_.setHeartbeatTimeout(3.0 * heartbeat_ms_ / 1000.0);
  }
  // the first value (also the reference for the continuous count)
  if (const auto v = node_.read(POSITION_VALUE, 0)) accept(*v, net_.now());
  return true;
}

bool Cia406Encoder::start(std::string&) {
  node_.nmt(NmtCommand::Start);
  return true;
}

Health Cia406Encoder::health() {
  Health h;
  h.present = !node_.heartbeatLost();
  h.output_on = node_.state() == NmtState::Operational;
  if (!node_.emergencies().empty() && node_.emergencies().back().code != 0) {
    h.fault = true;
    h.error = node_.emergencies().back().code;
    h.what = "encoder EMCY (" + emergencyText(uint16_t(h.error)) + ")";
  }
  return h;
}

void Cia406Encoder::onFrame(const CanFrame& f) {
  const uint64_t before = node_.tpdoCount(1);
  node_.onFrame(f);
  if (node_.tpdoCount(1) != before) {
    if (const auto v = node_.pdoValue(POSITION_VALUE, 0)) accept(uint32_t(*v), f.time);
  }
}

// The raw value into the continuous count: the change since the last one, wrapped into +-range/2
void Cia406Encoder::accept(uint32_t raw, double time) {
  const int64_t range = int64_t(range_);
  if (!have_) {
    total_ = (int64_t(raw) >= range / 2) ? int64_t(raw) - range : int64_t(raw);
    have_ = true;
  } else {
    int64_t delta = (int64_t(raw) - int64_t(last_raw_)) % range;
    if (delta >= range / 2) delta -= range;
    if (delta < -range / 2) delta += range;
    total_ += delta;
  }
  last_raw_ = raw;
  const double angle = direction_ * double(total_) / counts_per_rev_ * 2 * kPi - offset_;
  if (speed_object_) {
    if (const auto s = node_.pdoSigned(SPEED_VALUE, 1)) last_.velocity = direction_ * double(*s) / velocity_per_rad_s_;
  } else if (seen_ > 0 && time > prev_time_) {
    last_.velocity = (angle - prev_angle_) / (time - prev_time_);
  }
  prev_angle_ = angle, prev_time_ = time;
  last_.position = angle;
  last_.time = time;
  ++seen_;
}

SensorReading Cia406Encoder::sample() {
  if (!timer_ && send_sync_) {
    const uint64_t n = node_.tpdoCount(1);
    net_.send(syncFrame());
    net_.waitUntil([&] { return node_.tpdoCount(1) > n; }, reply_timeout_);
  } else {
    net_.poll();
  }
  SensorReading r = last_;
  r.stale = seen_ == read_count_;
  r.error = node_.heartbeatLost() ? 0x8130 : 0;  // CiA 301: life guard / heartbeat error
  read_count_ = seen_;
  return r;
}

void Cia406Encoder::setZero() {
  read();
  offset_ += last_.position;
  last_.position = 0.0;
  prev_angle_ = 0.0;
}

}  // namespace motorlab
