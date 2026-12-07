#include "drivers/canopen/canopen_node.h"

#include <cmath>
#include <cstdio>
#include <iostream>

namespace motorlab {

using namespace canopen;

CanOpenNode::CanOpenNode(CanNetwork& net, uint8_t node, double sdo_timeout)
    : net_(net), node_(node), sdo_timeout_(sdo_timeout) {}

std::vector<uint32_t> CanOpenNode::receiveIds() const {
  return {kEmcy + node_, tpdoId(1, node_), tpdoId(2, node_), tpdoId(3, node_), tpdoId(4, node_), kSdoTx + node_,
          kHeartbeat + node_};
}

bool CanOpenNode::onFrame(const CanFrame& f) {
  if (f.extended) return false;
  if (f.id == kSdoTx + node_) {
    sdo_reply_ = parseSdoReply(f);
    sdo_got_ = true;
    return true;
  }
  if (f.id == kHeartbeat + node_) {
    state_ = parseHeartbeat(f);
    if (state_ == NmtState::BootUp) state_ = NmtState::PreOperational;  // boot-up: then pre-operational
    last_heartbeat_ = f.time;
    return true;
  }
  if (f.id == kEmcy + node_ && f.len > 0) {
    emcy_.push_back(parseEmergency(f));
    if (emcy_.size() > 32) emcy_.pop_front();
    ++emcy_count_;
    return true;
  }
  for (int n = 1; n <= 4; ++n) {
    if (f.id != tpdoId(n, node_)) continue;
    Tpdo& t = tpdo_[n - 1];
    const auto raw = unpackPdo(t.mapping, f);
    for (size_t i = 0; i < raw.size(); ++i) {
      values_[objectKey(t.mapping[i].index, t.mapping[i].sub)] = {raw[i], t.mapping[i].bits};
    }
    ++t.count;
    t.time = f.time;
    return true;
  }
  return false;
}

void CanOpenNode::nmt(NmtCommand c) {
  net_.send(nmtFrame(c, node_));
  switch (c) {  // until a heartbeat says otherwise
    case NmtCommand::Start: state_ = NmtState::Operational; break;
    case NmtCommand::Stop: state_ = NmtState::Stopped; break;
    case NmtCommand::PreOperational: state_ = NmtState::PreOperational; break;
    default: state_ = NmtState::Unknown; break;
  }
}

bool CanOpenNode::heartbeatLost() const {
  if (heartbeat_timeout_ <= 0.0) return false;
  if (std::isnan(last_heartbeat_)) return false;  // never seen: not monitored yet
  return net_.now() - last_heartbeat_ > heartbeat_timeout_;
}

// ---- SDO ----
bool CanOpenNode::sdoExchange(const CanFrame& request, SdoReply& reply) {
  sdo_got_ = false;
  net_.send(request);
  if (!net_.waitUntil([&] { return sdo_got_; }, sdo_timeout_)) {
    last_abort_ = ABORT_TIMEOUT;
    last_error_ = "node " + std::to_string(node_) + ": no SDO reply";
    return false;
  }
  reply = sdo_reply_;
  if (reply.kind == SdoReply::Abort) {
    last_abort_ = reply.abort_code;
    char where[32];
    std::snprintf(where, sizeof where, " (0x%04X:%02X)", reply.index, reply.sub);
    last_error_ = "node " + std::to_string(node_) + where + ": " + sdoAbortText(reply.abort_code);
    return false;
  }
  return true;
}

std::optional<std::vector<uint8_t>> CanOpenNode::readBytes(uint16_t index, uint8_t sub) {
  SdoReply r;
  if (!sdoExchange(sdoUploadRequest(node_, index, sub), r)) return std::nullopt;
  if (r.kind == SdoReply::UploadExpedited) {
    std::vector<uint8_t> out;
    for (int i = 0; i < r.size; ++i) out.push_back(uint8_t(r.value >> (8 * i)));
    return out;
  }
  if (r.kind != SdoReply::UploadSegmented) {
    last_error_ = "node " + std::to_string(node_) + ": unexpected SDO reply";
    return std::nullopt;
  }
  std::vector<uint8_t> out;
  bool toggle = false;
  for (int segment = 0; segment < 4096; ++segment) {
    if (!sdoExchange(sdoUploadSegmentRequest(node_, toggle), r)) return std::nullopt;
    if (r.kind != SdoReply::UploadSegment || r.toggle != toggle) {
      net_.send(sdoAbortFrame(kSdoRx, node_, index, sub, ABORT_TOGGLE));
      last_error_ = "node " + std::to_string(node_) + ": SDO segment out of order";
      return std::nullopt;
    }
    out.insert(out.end(), r.data.begin(), r.data.end());
    if (r.last) return out;
    toggle = !toggle;
  }
  return std::nullopt;
}

std::optional<uint32_t> CanOpenNode::read(uint16_t index, uint8_t sub) {
  const auto bytes = readBytes(index, sub);
  if (!bytes) return std::nullopt;
  uint32_t v = 0;
  for (size_t i = 0; i < bytes->size() && i < 4; ++i) v |= uint32_t((*bytes)[i]) << (8 * i);
  return v;
}

std::optional<int64_t> CanOpenNode::readSigned(uint16_t index, uint8_t sub, int bits) {
  const auto v = read(index, sub);
  if (!v) return std::nullopt;
  return signExtend(*v, bits);
}

std::optional<std::string> CanOpenNode::readString(uint16_t index, uint8_t sub) {
  const auto bytes = readBytes(index, sub);
  if (!bytes) return std::nullopt;
  std::string s(bytes->begin(), bytes->end());
  while (!s.empty() && s.back() == '\0') s.pop_back();
  return s;
}

bool CanOpenNode::write(uint16_t index, uint8_t sub, uint32_t value, int size) {
  SdoReply r;
  if (!sdoExchange(sdoDownloadExpedited(node_, index, sub, value, size), r)) return false;
  if (r.kind != SdoReply::DownloadAck) {
    last_error_ = "node " + std::to_string(node_) + ": unexpected SDO reply to a download";
    return false;
  }
  return true;
}

// ---- PDO ----
bool CanOpenNode::configurePdo(bool tpdo, int n, const std::vector<PdoEntry>& mapping, uint8_t transmission,
                               uint16_t event_timer_ms) {
  if (n < 1 || n > 4 || mapping.size() > 8) return false;
  int bits = 0;
  for (const auto& e : mapping) bits += e.bits;
  if (bits > 64) {
    last_error_ = "PDO mapping longer than 8 bytes";
    return false;
  }
  const uint16_t comm = uint16_t((tpdo ? 0x1800 : 0x1400) + n - 1);
  const uint16_t map = uint16_t((tpdo ? 0x1A00 : 0x1600) + n - 1);
  const uint32_t cob = tpdo ? tpdoId(n, node_) : rpdoId(n, node_);
  bool ok = write(comm, 1, cob | 0x80000000u, 4)  // invalid while it changes
            && write(map, 0, 0, 1);
  for (size_t i = 0; ok && i < mapping.size(); ++i) ok = write(map, uint8_t(i + 1), mapping[i].raw(), 4);
  ok = ok && write(map, 0, uint32_t(mapping.size()), 1) && write(comm, 2, transmission, 1);
  if (ok && tpdo && (transmission >= 254 || event_timer_ms > 0)) ok = write(comm, 5, event_timer_ms, 2);
  ok = ok && write(comm, 1, cob, 4);
  if (!ok) {
    std::cerr << "canopen: node " << int(node_) << ": " << (tpdo ? "TPDO" : "RPDO") << n
              << " not configured: " << last_error_ << '\n';
    return false;
  }
  if (tpdo) tpdo_[n - 1] = Tpdo{mapping};
  else rpdo_[n - 1] = mapping;
  return true;
}

bool CanOpenNode::configureTpdo(int n, const std::vector<PdoEntry>& mapping, uint8_t transmission,
                                uint16_t event_timer_ms) {
  return configurePdo(true, n, mapping, transmission, event_timer_ms);
}

bool CanOpenNode::configureRpdo(int n, const std::vector<PdoEntry>& mapping, uint8_t transmission) {
  return configurePdo(false, n, mapping, transmission, 0);
}

bool CanOpenNode::enableTpdo(int n, const std::vector<PdoEntry>& mapping, uint8_t transmission,
                             uint16_t event_timer_ms) {
  if (n < 1 || n > 4) return false;
  const uint16_t comm = uint16_t(0x1800 + n - 1);
  const uint32_t cob = tpdoId(n, node_);
  const bool ok = write(comm, 1, cob | 0x80000000u, 4) && write(comm, 2, transmission, 1) &&
                  (transmission < 254 || write(comm, 5, event_timer_ms, 2)) && write(comm, 1, cob, 4);
  if (!ok) {
    std::cerr << "canopen: node " << int(node_) << ": TPDO" << n << " not switched on: " << last_error_ << '\n';
    return false;
  }
  tpdo_[n - 1] = Tpdo{mapping};
  return true;
}

bool CanOpenNode::enableRpdo(int n, const std::vector<PdoEntry>& mapping) {
  if (n < 1 || n > 4) return false;
  const uint16_t comm = uint16_t(0x1400 + n - 1);
  const auto cob = read(comm, 1);
  if (cob && (*cob & 0x80000000u) && !write(comm, 1, rpdoId(n, node_), 4)) {
    std::cerr << "canopen: node " << int(node_) << ": RPDO" << n << " not switched on: " << last_error_ << '\n';
    return false;
  }
  rpdo_[n - 1] = mapping;
  return true;
}

bool CanOpenNode::sendRpdo(int n, const std::vector<uint64_t>& values) {
  if (n < 1 || n > 4 || rpdo_[n - 1].empty()) return false;
  return net_.send(packPdo(rpdoId(n, node_), rpdo_[n - 1], values));
}

std::optional<uint64_t> CanOpenNode::pdoValue(uint16_t index, uint8_t sub) const {
  const auto it = values_.find(objectKey(index, sub));
  if (it == values_.end()) return std::nullopt;
  return it->second.first;
}

std::optional<int64_t> CanOpenNode::pdoSigned(uint16_t index, uint8_t sub) const {
  const auto it = values_.find(objectKey(index, sub));
  if (it == values_.end()) return std::nullopt;
  return signExtend(it->second.first, it->second.second);
}

std::vector<PdoEntry> pdoMappingFromJson(const nlohmann::json& map) {
  std::vector<PdoEntry> out;
  for (const auto& e : map) {
    if (!e.is_array() || e.size() != 3) continue;
    const uint32_t index = e[0].is_string() ? uint32_t(std::stoul(e[0].get<std::string>(), nullptr, 0)) : e[0].get<uint32_t>();
    const uint32_t sub = e[1].is_string() ? uint32_t(std::stoul(e[1].get<std::string>(), nullptr, 0)) : e[1].get<uint32_t>();
    out.push_back({uint16_t(index), uint8_t(sub), uint8_t(e[2].get<int>())});
  }
  return out;
}

// ---- the generic device ----
std::unique_ptr<CanDevice> makeCanOpenDevice(const nlohmann::json& e, CanNetwork& net) {
  const int node = e.value("node", 0);
  if (node < 1 || node > 127) {
    std::cerr << "canopen: \"node\" must be 1..127\n";
    return nullptr;
  }
  return std::make_unique<CanOpenDevice>(e.value("name", "canopen"), net, e);
}

CanOpenDevice::CanOpenDevice(const std::string& name, CanNetwork& net, const nlohmann::json& config)
    : CanDevice(name, net), node_(net, uint8_t(config.value("node", 1)), config.value("sdo_timeout", 0.05)),
      config_(config) {}

bool CanOpenDevice::probe(std::string& why) {
  const auto type = node_.read(0x1000, 0);
  if (!type) {
    why = "node " + std::to_string(node_.node()) + " does not answer: " + node_.lastError();
    return false;
  }
  device_type_ = *type;
  if (const auto s = node_.readString(0x1008, 0)) device_name_ = *s;  // optional object
  return true;
}

bool CanOpenDevice::configure(std::string& why) {
  const int hb = config_.value("heartbeat_ms", 0);
  if (hb > 0 && node_.write(0x1017, 0, uint32_t(hb), 2)) node_.setHeartbeatTimeout(3.0 * hb / 1000.0);
  for (const char* kind : {"tpdo", "rpdo"}) {
    if (!config_.contains(kind)) continue;
    for (const auto& p : config_[kind]) {
      const auto mapping = pdoMappingFromJson(p.value("map", nlohmann::json::array()));
      const int n = p.value("n", 1);
      const bool ok = std::string(kind) == "tpdo"
                          ? node_.configureTpdo(n, mapping, uint8_t(p.value("transmission", 255)),
                                                uint16_t(p.value("event_timer_ms", 0)))
                          : node_.configureRpdo(n, mapping, uint8_t(p.value("transmission", 255)));
      if (!ok) {
        why = std::string(kind) + std::to_string(n) + ": " + node_.lastError();
        return false;
      }
    }
  }
  return true;
}

bool CanOpenDevice::start(std::string&) {
  node_.nmt(NmtCommand::Start);
  return true;
}

Health CanOpenDevice::health() {
  Health h;
  h.present = !node_.heartbeatLost();
  h.output_on = node_.state() == NmtState::Operational;
  if (!node_.emergencies().empty() && node_.emergencies().back().code != 0) {
    h.fault = true;
    h.error = node_.emergencies().back().code;
    h.what = "EMCY (" + emergencyText(uint16_t(h.error)) + ")";
  }
  return h;
}

}  // namespace motorlab
