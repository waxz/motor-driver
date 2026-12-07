// A CANopen drive (servo / motor controller) as a CanActuator: the CiA 402 power state machine bound
// to the standard flow, every value through the drive's profile (cia402_profile.h).
//
//   flow binding     probe: device type, name, rated torque over SDO; configure: PDOs (mapped, or the
//                    factory mapping switched on), the profile's setup writes, heartbeat, NMT start;
//                    start: shutdown -> switch on -> enable operation (targets set to the present state
//                    first); stop: shutdown; clearFault: fault reset (bit 7 edge); health: statusword,
//                    heartbeat, the latest reply
//   translation      the profile: "cia402" (standard) or "dm_canopen" (Damiao CANopen firmware), ...
//   transport        CanOpenNode (SDO / PDO / NMT) on any CanBus adapter
//
//   {"protocol": "cia402", "name": "knee", "node": 3,
//    "profile": "cia402",         the translation (default "cia402")
//    "direction": 1,              -1 flips position, velocity and torque
//    "profile_acceleration": 20,  rad/s^2 for the profile modes
//    "sync": true,                send SYNC after each command (TPDOs on SYNC); false: TPDOs on event
//    "heartbeat_ms": 100, "reply_timeout": 0.005, "sdo_timeout": 0.05,
//    ...the profile's own keys (counts_per_rad, rated_torque, torque_ramp, ...)}
//
// Impedance (MIT) commands run in the profile's torque mode with the spring and damper computed on the
// host from the latest feedback (CiA 402 has no impedance mode).

#ifndef MOTORLAB_DRIVERS_CANOPEN_CIA402_DRIVE_H
#define MOTORLAB_DRIVERS_CANOPEN_CIA402_DRIVE_H

#include "drivers/canopen/canopen_node.h"
#include "drivers/canopen/cia402.h"
#include "drivers/canopen/cia402_profile.h"

#include <cstdint>
#include <limits>
#include <memory>

namespace motorlab {

class Cia402Drive : public CanActuator {
public:
  Cia402Drive(const std::string& name, CanNetwork& net, const nlohmann::json& config,
              std::unique_ptr<cia402::Cia402Profile> profile);

  std::string protocol() const override { return "cia402"; }
  std::string model() const override { return model_; }
  std::vector<uint32_t> receiveIds() const override { return node_.receiveIds(); }
  void onFrame(const CanFrame& frame) override { node_.onFrame(frame); }
  CanOpenNode* canopen() override { return &node_; }

  // flow steps
  bool probe(std::string& why) override;
  bool configure(std::string& why) override;
  bool start(std::string& why) override;
  void stop() override;
  bool clearFault(std::string& why) override;
  void shutdown() override;
  Health health() override;

  // CiA 402 specifics
  cia402::State state() const { return cia402::decode(statusword_); }
  uint16_t statusword() const { return statusword_; }
  int opMode() const { return op_mode_; }
  std::string opModeName() const { return profile_->modeName(op_mode_); }
  uint16_t errorCode() const { return error_code_; }  // 0x603F, read when the drive faulted
  bool quickStop();
  void setZero();  // the present position reads 0 from now on (host side)
  double ratedTorque() const { return profile_->ratedTorque(); }
  const cia402::Cia402Profile& profile() const { return *profile_; }

protected:
  Feedback transact(const Command& command) override;
  Feedback poll() override;

private:
  bool switchMode(int mode);
  bool walk(uint16_t controlword, cia402::State target, std::string& why);
  bool exchange();  // SYNC (if used), then wait for the TPDOs
  void decodeTpdos(bool fresh);
  bool refreshFromSdo();
  void writeIfChanged(uint16_t index, uint8_t sub, uint64_t raw, int size, uint64_t& cache);
  Feedback current(bool fresh);

  CanOpenNode node_;
  nlohmann::json config_;
  std::unique_ptr<cia402::Cia402Profile> profile_;
  std::string model_ = "cia402";
  double direction_, profile_acceleration_;
  bool sync_;
  int heartbeat_ms_;
  double reply_timeout_;
  bool pdo_ok_ = false;
  bool answered_ = false;
  int op_mode_ = -1;
  uint16_t statusword_ = 0;
  uint16_t error_code_ = 0;
  double zero_ = 0.0;
  uint64_t last_target_ = ~0ull;
  uint64_t cached_profile_velocity_ = ~0ull, cached_max_torque_ = ~0ull;
  Feedback state_;  // the decoded state (host side: direction and zero applied)
};

}  // namespace motorlab

#endif  // MOTORLAB_DRIVERS_CANOPEN_CIA402_DRIVE_H
