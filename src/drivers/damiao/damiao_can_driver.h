// A Damiao motor (MIT / CAN firmware) on a CAN bus: a CanActuator (drivers/can/can_device.h).
//
//   flow binding     probe: a refresh request is answered; configure: the CTRL_MODE register is read;
//                    start: enable frame (FF..FC), the reply says enabled; stop: disable (FF..FD);
//                    clearFault: clear-error frame (FF..FB); health: the feedback's state nibble
//                    (1 enabled, 0 disabled, 8 over-voltage, 9 under-voltage, A over-current,
//                    B MOS over-temperature, C coil over-temperature, D communication lost, E overload)
//   translation      drivers/damiao/damiao_can.h: Command <-> MIT / pos-vel / vel / CSP frames,
//                    feedback frame <-> Feedback (SI), registers
//   transport        any CanBus adapter
//
//   {"protocol": "damiao", "name": "joint1", "type": "DM4310", "id": 1, "master": 17, "reply_timeout": 0.004}
// (or the older {"driver": "damiao_can", "bus": {...}, "motors": [...]})
//
// Every command is one exchange: the frame goes out, the motor's feedback frame comes back (within
// "reply_timeout" s, else stale). A command in another mode first switches CTRL_MODE (written, read
// back); if the drive does not take it, the command is not sent (rejected). Motors may share a master
// id (the low 4 bits of the motor id tell them apart).

#ifndef MOTORLAB_DRIVERS_DAMIAO_DAMIAO_CAN_DRIVER_H
#define MOTORLAB_DRIVERS_DAMIAO_DAMIAO_CAN_DRIVER_H

#include "drivers/can/can_device.h"
#include "drivers/damiao/damiao_protocol.h"

#include <optional>

namespace motorlab {

class DamiaoMotor : public CanActuator {
public:
  DamiaoMotor(const std::string& name, CanNetwork& net, damiao::DM_Motor_Type type, uint32_t id, uint32_t master,
              double reply_timeout);

  std::string protocol() const override { return "damiao"; }
  std::string model() const override;
  std::vector<uint32_t> receiveIds() const override { return {master_}; }
  void onFrame(const CanFrame& frame) override;

  // flow steps
  bool probe(std::string& why) override;
  bool configure(std::string& why) override;
  bool start(std::string& why) override;
  void stop() override;
  bool clearFault(std::string& why) override;
  Health health() override;

  // Damiao specifics
  std::optional<double> readRegister(int rid);
  bool writeRegister(int rid, double value);   // written and read back
  bool saveRegisters();                        // to flash (the drive must be disabled)
  bool setZero();                              // the current position becomes 0 (stored by the drive)
  int dmMode() const { return mode_; }         // the DM mode the motor is in (-1: unknown)
  uint32_t canId() const { return id_; }
  uint32_t masterId() const { return master_; }
  damiao::DM_Motor_Type type() const { return type_; }

protected:
  Feedback transact(const Command& command) override;
  Feedback poll() override;

private:
  enum class Await { Feedback, Register };
  bool exchange(const CanFrame& frame, Await what, double timeout = -1.0);
  std::optional<uint32_t> readRaw(uint8_t rid);
  bool writeRaw(uint8_t rid, uint32_t raw);
  bool switchMode(damiao::Control_Mode mode);

  damiao::DM_Motor_Type type_;
  uint32_t id_, master_;
  double reply_timeout_;
  int mode_ = -1;
  Feedback reply_;          // the latest decoded reply
  bool answered_ = false;   // the latest exchange got its reply
  bool got_feedback_ = false, got_register_ = false;
  uint8_t reg_rid_ = 0;
  uint32_t reg_raw_ = 0;
};

}  // namespace motorlab

#endif  // MOTORLAB_DRIVERS_DAMIAO_DAMIAO_CAN_DRIVER_H
