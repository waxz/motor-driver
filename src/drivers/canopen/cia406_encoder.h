// A CANopen encoder (CiA 406) as a CanSensor: position value 0x6004 streamed in TPDO1, turned into
// a continuous angle (rad) across the measuring range's wrap; velocity from 0x6030:01 or from the
// positions.
//
//   {"protocol": "cia406", "name": "knee_enc", "node": 5,
//    "counts_per_rev": 16384,      measuring units per revolution (default: the encoder's 0x6001)
//    "range": 4294967296,          total measuring range in counts, where the value wraps (default: 0x6002, else 2^32)
//    "direction": 1, "offset": 0.0,
//    "tpdo": "timer",              "timer": the encoder sends every period_ms; "sync": on SYNC
//    "period_ms": 2,
//    "send_sync": true,            "sync" mode: read() sends the SYNC (false: an actuator on the bus does)
//    "speed_object": false,        map 0x6030:01 (int16) too, scaled by velocity_per_rad_s
//    "velocity_per_rad_s": ...,    default counts_per_rev / 2 pi (counts/s)
//    "configure_pdo": true, "heartbeat_ms": 100, "reply_timeout": 0.005}

#ifndef MOTORLAB_DRIVERS_CANOPEN_CIA406_ENCODER_H
#define MOTORLAB_DRIVERS_CANOPEN_CIA406_ENCODER_H

#include "drivers/canopen/canopen_node.h"

namespace motorlab {

class Cia406Encoder : public CanSensor {
public:
  Cia406Encoder(const std::string& name, CanNetwork& net, const nlohmann::json& config);

  std::string protocol() const override { return "cia406"; }
  std::string model() const override { return model_; }
  std::string sensorKind() const override { return "encoder"; }
  std::vector<uint32_t> receiveIds() const override { return node_.receiveIds(); }
  void onFrame(const CanFrame& frame) override;
  CanOpenNode* canopen() override { return &node_; }

  // flow steps (start / stop: NMT operational = streaming)
  bool probe(std::string& why) override;
  bool configure(std::string& why) override;
  bool start(std::string& why) override;
  void stop() override { node_.nmt(canopen::NmtCommand::PreOperational); }
  bool clearFault(std::string&) override { return true; }
  Health health() override;

  double countsPerRev() const { return counts_per_rev_; }
  void setZero();  // the present angle reads 0 from now on

protected:
  SensorReading sample() override;

private:
  void accept(uint32_t raw, double time);

  CanOpenNode node_;
  nlohmann::json config_;
  std::string model_ = "cia406";
  double counts_per_rev_, range_, direction_, offset_, velocity_per_rad_s_;
  bool timer_, send_sync_, speed_object_, configure_pdo_;
  int period_ms_, heartbeat_ms_;
  double reply_timeout_;
  // continuous count across the range's wrap
  bool have_ = false;
  uint32_t last_raw_ = 0;
  int64_t total_ = 0;
  uint64_t seen_ = 0, read_count_ = 0;
  SensorReading last_;
  double prev_angle_ = 0.0, prev_time_ = 0.0;
};

}  // namespace motorlab

#endif  // MOTORLAB_DRIVERS_CANOPEN_CIA406_ENCODER_H
