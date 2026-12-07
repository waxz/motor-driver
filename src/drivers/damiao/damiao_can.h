// The Damiao (DM) motor protocol as CAN frames, independent of what carries them (drivers/can):
// command frames for every mode, the enable / disable / zero / refresh commands, register reads and
// writes, and the feedback decode. Values as in the DM SDK (u2can/include/damiao.h) and manual.
//
// Frame ids: commands go to the motor's id (+ 0x100 position-velocity, + 0x200 velocity, + 0x300
// position-force, + 0x400 / 0x500 / 0x600 the CSP modes); register access and refresh go to 0x7FF;
// replies come from the motor's master id.

#ifndef MOTORLAB_DRIVERS_DAMIAO_DAMIAO_CAN_H
#define MOTORLAB_DRIVERS_DAMIAO_DAMIAO_CAN_H

#include "core/types.h"
#include "drivers/can/can_bus.h"
#include "drivers/damiao/damiao_protocol.h"

#include <optional>

namespace motorlab::damiao {

enum Special : uint8_t { CMD_ENABLE = 0xFC, CMD_DISABLE = 0xFD, CMD_ZERO = 0xFE, CMD_CLEAR_ERROR = 0xFB };
constexpr uint32_t kRegisterId = 0x7FF;

// ---- commands ----
CanFrame mitFrame(uint32_t id, DM_Motor_Type type, double kp, double kd, double q, double dq, double tau);
CanFrame posVelFrame(uint32_t id, double position, double velocity);
CanFrame velFrame(uint32_t id, double velocity);
CanFrame posForceFrame(uint32_t id, double position, uint16_t speed_raw, uint16_t torque_raw);
CanFrame posVelCspFrame(uint32_t id, double position, double velocity);
CanFrame velCspFrame(uint32_t id, double velocity);
CanFrame torCspFrame(uint32_t id, double torque);
CanFrame specialFrame(uint32_t id, Special command);
CanFrame refreshFrame(uint32_t id);
CanFrame readRegisterFrame(uint32_t id, uint8_t rid);
CanFrame writeRegisterFrame(uint32_t id, uint8_t rid, uint32_t raw);
CanFrame saveRegistersFrame(uint32_t id);

// The command frame for a generic command in DM mode `mode` (dmMode(command))
CanFrame commandFrame(uint32_t id, DM_Motor_Type type, Control_Mode mode, const Command& command);

// ---- registers ----
bool registerIsInteger(uint8_t rid);                 // else float
uint32_t registerRaw(uint8_t rid, double value);     // the 4 bytes as sent
double registerValue(uint8_t rid, uint32_t raw);

// ---- replies ----
struct Reply {
  enum Kind { FeedbackReply, RegisterReply, Other } kind = Other;
  uint32_t motor = 0;      // the motor's id (low 4 bits in a feedback frame)
  Feedback feedback;       // FeedbackReply: decoded and unbiased (see unbiasedFeedback)
  uint8_t rid = 0;         // RegisterReply
  uint32_t raw = 0;
  bool write = false;      // RegisterReply: the echo of a write (else a read's answer)
};
// What a frame from the bus is; `type` decodes the feedback ranges
Reply parseReply(const CanFrame& frame, DM_Motor_Type type);

// ---- the motor's side (simulated motors, bus sniffing) ----
// What a frame sent to a motor asks for
struct Request {
  enum Kind { CommandRequest, SpecialRequest, RefreshRequest, ReadRegister, WriteRegister, SaveRegisters, Unknown };
  Kind kind = Unknown;
  uint32_t motor = 0;            // the motor's id
  Control_Mode mode = MIT_MODE;  // CommandRequest: the DM mode its frame id belongs to
  Command command;               // CommandRequest: decoded (MIT with kp = kd = 0 reads as Mode::Torque)
  Special special = CMD_ENABLE;  // SpecialRequest
  uint8_t rid = 0;               // register requests
  uint32_t raw = 0;              // WriteRegister
};
Request decodeRequest(const CanFrame& frame, DM_Motor_Type type);
// The register reply / write echo a motor sends
CanFrame registerReplyFrame(uint32_t reply_id, uint32_t motor_id, uint8_t rid, uint32_t raw, bool write);

// The feedback frame a motor sends (for simulated motors): truncated 16 / 12-bit codes
CanFrame feedbackFrame(uint32_t reply_id, uint32_t motor_id, DM_Motor_Type type, const Feedback& f);

}  // namespace motorlab::damiao

#endif  // MOTORLAB_DRIVERS_DAMIAO_DAMIAO_CAN_H
