// One CANopen node seen from the host (the NMT master / SDO client), on a CanNetwork: NMT, SDO
// access, PDO configuration and the latest PDO values, EMCY history, heartbeat monitoring. Device
// profiles (CiA 402 drives, CiA 406 encoders) build on it; CanOpenDevice ("canopen") exposes a bare
// node for anything else (I/O modules, sensors without a profile).
//
//   CanOpenNode node(net, 3);
//   node.read(0x1000, 0);                                 // device type (SDO upload)
//   node.write(0x1017, 0, 100, 2);                        // heartbeat every 100 ms (SDO download)
//   node.configureTpdo(1, {{0x6041, 0, 16}, {0x6064, 0, 32}}, 1);   // statusword + position on every SYNC
//   node.nmt(NmtCommand::Start);
//   net.send(syncFrame()); ... node.pdoSigned(0x6064, 0)  // the position from TPDO1
//
// Generic device config:
//   {"protocol": "canopen", "name": "io", "node": 7, "start": true, "heartbeat_ms": 100,
//    "tpdo": [{"n": 1, "map": [["0x6000", 1, 8]], "transmission": 255, "event_timer_ms": 10}],
//    "rpdo": [{"n": 1, "map": [["0x6200", 1, 8]]}]}

#ifndef MOTORLAB_DRIVERS_CANOPEN_CANOPEN_NODE_H
#define MOTORLAB_DRIVERS_CANOPEN_CANOPEN_NODE_H

#include "drivers/can/can_device.h"
#include "drivers/canopen/canopen.h"

#include <deque>
#include <limits>
#include <map>
#include <optional>

namespace motorlab {

class CanOpenNode {
public:
  CanOpenNode(CanNetwork& net, uint8_t node, double sdo_timeout = 0.05);

  uint8_t node() const { return node_; }
  std::vector<uint32_t> receiveIds() const;  // EMCY, TPDO1..4, SDO server->client, heartbeat
  bool onFrame(const CanFrame& frame);       // true if it was this node's

  // ---- NMT ----
  void nmt(canopen::NmtCommand command);
  // From heartbeats / boot-up (Unknown until one came; the host's own command is assumed until then)
  canopen::NmtState state() const { return state_; }
  double lastHeartbeat() const { return last_heartbeat_; }
  // Consumer side: lost when no heartbeat came for `timeout` s (0: not monitored)
  void setHeartbeatTimeout(double timeout) { heartbeat_timeout_ = timeout; }
  bool heartbeatLost() const;

  // ---- SDO (client) ----
  std::optional<uint32_t> read(uint16_t index, uint8_t sub);  // expedited, or segmented of <= 4 bytes
  std::optional<int64_t> readSigned(uint16_t index, uint8_t sub, int bits);
  std::optional<std::vector<uint8_t>> readBytes(uint16_t index, uint8_t sub);  // any length (segmented)
  std::optional<std::string> readString(uint16_t index, uint8_t sub);
  bool write(uint16_t index, uint8_t sub, uint32_t value, int size);  // expedited, size 1..4 bytes
  uint32_t lastAbort() const { return last_abort_; }
  const std::string& lastError() const { return last_error_; }
  void setSdoTimeout(double timeout) { sdo_timeout_ = timeout; }

  // ---- PDO ----
  // Configures the node's PDO n (1..4) over SDO (CiA 301: disable, map, transmission type, enable)
  // and uses it. transmission: 1..240 every n-th SYNC, 254 / 255 event-driven (event_timer_ms: cyclic)
  bool configureTpdo(int n, const std::vector<canopen::PdoEntry>& mapping, uint8_t transmission,
                     uint16_t event_timer_ms = 0);
  bool configureRpdo(int n, const std::vector<canopen::PdoEntry>& mapping, uint8_t transmission = 255);
  // A PDO the node maps itself (factory mapping): leave the mapping, set the transmission and switch it on
  bool enableTpdo(int n, const std::vector<canopen::PdoEntry>& mapping, uint8_t transmission,
                  uint16_t event_timer_ms = 0);
  bool enableRpdo(int n, const std::vector<canopen::PdoEntry>& mapping);
  // A PDO the node already has (pre-mapped device): use it without configuring
  void useTpdo(int n, const std::vector<canopen::PdoEntry>& mapping) { tpdo_[n - 1].mapping = mapping; }
  void useRpdo(int n, const std::vector<canopen::PdoEntry>& mapping) { rpdo_[n - 1] = mapping; }
  bool sendRpdo(int n, const std::vector<uint64_t>& values);

  // The latest values the node sent in its TPDOs (raw / sign-extended)
  std::optional<uint64_t> pdoValue(uint16_t index, uint8_t sub) const;
  std::optional<int64_t> pdoSigned(uint16_t index, uint8_t sub) const;
  uint64_t tpdoCount(int n) const { return tpdo_[n - 1].count; }
  double tpdoTime(int n) const { return tpdo_[n - 1].time; }

  // ---- EMCY ----
  const std::deque<canopen::Emergency>& emergencies() const { return emcy_; }  // the latest 32
  uint64_t emergencyCount() const { return emcy_count_; }

private:
  struct Tpdo {
    std::vector<canopen::PdoEntry> mapping;
    uint64_t count = 0;
    double time = std::numeric_limits<double>::quiet_NaN();
  };
  bool sdoExchange(const CanFrame& request, canopen::SdoReply& reply);
  bool configurePdo(bool tpdo, int n, const std::vector<canopen::PdoEntry>& mapping, uint8_t transmission,
                    uint16_t event_timer_ms);

  CanNetwork& net_;
  uint8_t node_;
  double sdo_timeout_;
  canopen::NmtState state_ = canopen::NmtState::Unknown;
  double last_heartbeat_ = std::numeric_limits<double>::quiet_NaN();
  double heartbeat_timeout_ = 0.0;
  bool sdo_got_ = false;
  canopen::SdoReply sdo_reply_;
  uint32_t last_abort_ = 0;
  std::string last_error_;
  Tpdo tpdo_[4];
  std::vector<canopen::PdoEntry> rpdo_[4];
  std::map<uint32_t, std::pair<uint64_t, int>> values_;  // objectKey -> (raw, bits)
  std::deque<canopen::Emergency> emcy_;
  uint64_t emcy_count_ = 0;
};

// PDO mapping from JSON: [["0x6041", 0, 16], [24676, 0, 32], ...] (index as number or hex string)
std::vector<canopen::PdoEntry> pdoMappingFromJson(const nlohmann::json& map);

// A bare CANopen node as a device ("canopen"): NMT, SDO and PDO access through canopen()
class CanOpenDevice : public CanDevice {
public:
  CanOpenDevice(const std::string& name, CanNetwork& net, const nlohmann::json& config);
  std::string protocol() const override { return "canopen"; }
  std::string kind() const override { return "node"; }
  std::string model() const override { return device_name_.empty() ? "canopen" : device_name_; }
  std::vector<uint32_t> receiveIds() const override { return node_.receiveIds(); }
  void onFrame(const CanFrame& frame) override { node_.onFrame(frame); }
  CanOpenNode* canopen() override { return &node_; }
  bool autostart() const override { return config_.value("start", true); }  // NMT operational at once

  // flow steps (start / stop: NMT operational / pre-operational)
  bool probe(std::string& why) override;
  bool configure(std::string& why) override;
  bool start(std::string& why) override;
  void stop() override { node_.nmt(canopen::NmtCommand::PreOperational); }
  bool clearFault(std::string&) override { return true; }
  Health health() override;
  uint32_t deviceType() const { return device_type_; }

private:
  CanOpenNode node_;
  nlohmann::json config_;
  uint32_t device_type_ = 0;
  std::string device_name_;
};

}  // namespace motorlab

#endif  // MOTORLAB_DRIVERS_CANOPEN_CANOPEN_NODE_H
