// Damiao (DM) protocol facts shared by the real driver and the simulator: mode numbers, motor
// types and their feedback ranges, registers, error codes, and the mapping to motorlab::Mode.
// Pure data: no SDK, no simulation. Values match the DM SDK (damiao.h).

#ifndef MOTORLAB_DRIVERS_DAMIAO_PROTOCOL_H
#define MOTORLAB_DRIVERS_DAMIAO_PROTOCOL_H

#include "core/types.h"

#include <string>

namespace motorlab::damiao {

// Same values as damiao::Control_Mode
enum Control_Mode {
  MIT_MODE = 1,
  POS_VEL_MODE = 2,
  VEL_MODE = 3,
  POS_FORCE_MODE = 4,
  POS_VEL_CSP_MODE = 5,
  VEL_CSP_MODE = 6,
  TORQUE_CSP_MODE = 7,
};

// Same order as damiao::DM_Motor_Type
enum DM_Motor_Type {
  DM4310, DM4310_48V, DM4340, DM4340_48V, DM6006, DM6248P, DM8006,
  DM8009, DM10010L, DM10010, DMH3510, DMH6215, DMG6220, DMJH11, Num_Of_Motor
};

// Register ids, same values as damiao::DM_REG (the ones motorlab uses)
enum DM_REG {
  ACC = 4, DEC = 5, MAX_SPD = 6, TIMEOUT = 9, CTRL_MODE = 10, Inertia = 12,
  PMAX = 21, VMAX = 22, TMAX = 23, I_BW = 24, KP_ASR = 25, KI_ASR = 26, KP_APR = 27, KI_APR = 28,
};

// State / error code in the feedback frame
enum Motor_Err { ERR_DISABLED = 0, ERR_ENABLED = 1, ERR_COMM_LOST = 0xD };

// Fixed-point ranges of the CAN feedback frame (16-bit position, 12-bit velocity and torque)
struct Limit_param {
  float Q_MAX;
  float DQ_MAX;
  float TAU_MAX;
};

Limit_param limitParam(DM_Motor_Type type);
const char* motorTypeName(DM_Motor_Type type);
bool motorTypeFromName(const std::string& name, DM_Motor_Type& type);

// DM mode that carries a generic command (Torque goes through MIT with kp = kd = 0; a finite
// torque limit makes PositionProfile a POS_FORCE command)
Control_Mode dmMode(const Command& command);
Mode genericMode(Control_Mode mode);

// The motor encodes feedback by truncation to 16 / 12-bit codes; the SDK decodes the step's lower
// edge, so every value reads 1/2 step low (true 0 reads as -1/2 step). Adds that half step back.
Feedback unbiasedFeedback(const Feedback& sdk_decoded, DM_Motor_Type type);

// POS_FORCE command fields: 0..10000 = 0..100 rad/s and 0..100 % of TAU_MAX
inline double posForceSpeed(unsigned raw) { return (raw > 10000 ? 10000 : raw) / 100.0; }
inline double posForceTorque(unsigned raw, float tau_max) { return (raw > 10000 ? 10000 : raw) / 10000.0 * tau_max; }

}  // namespace motorlab::damiao

#endif  // MOTORLAB_DRIVERS_DAMIAO_PROTOCOL_H
