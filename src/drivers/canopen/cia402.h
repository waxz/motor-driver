// CiA 402 (CANopen drives and motion control) facts shared by the drive device and the simulated
// drive: object indices, modes of operation, the power state machine (statusword decode, controlword
// commands). Pure data.

#ifndef MOTORLAB_DRIVERS_CANOPEN_CIA402_H
#define MOTORLAB_DRIVERS_CANOPEN_CIA402_H

#include <cstdint>

namespace motorlab::cia402 {

// Objects
enum Object : uint16_t {
  ERROR_CODE = 0x603F, CONTROLWORD = 0x6040, STATUSWORD = 0x6041, MODES = 0x6060, MODES_DISPLAY = 0x6061,
  POSITION_ACTUAL = 0x6064, VELOCITY_ACTUAL = 0x606C, TARGET_TORQUE = 0x6071, MAX_TORQUE = 0x6072,
  RATED_TORQUE = 0x6076, TORQUE_ACTUAL = 0x6077, TARGET_POSITION = 0x607A, PROFILE_VELOCITY = 0x6081,
  PROFILE_ACCELERATION = 0x6083, PROFILE_DECELERATION = 0x6084, TARGET_VELOCITY = 0x60FF, SUPPORTED_MODES = 0x6502,
};

// Modes of operation (0x6060 / 0x6061)
enum OpMode : int8_t {
  NO_MODE = 0, PROFILE_POSITION = 1, PROFILE_VELOCITY_MODE = 3, PROFILE_TORQUE = 4, HOMING = 6,
  CYCLIC_POSITION = 8, CYCLIC_VELOCITY = 9, CYCLIC_TORQUE = 10,
};
const char* opModeName(int mode);
// 0x6502 bit for a mode (bit 0 = PP, 2 = PV, 3 = PT, 5 = HM, 7 = CSP, 8 = CSV, 9 = CST)
inline uint32_t supportedBit(int mode) { return mode >= 1 ? 1u << (mode - 1) : 0; }

// Power state machine
enum class State {
  NotReadyToSwitchOn, SwitchOnDisabled, ReadyToSwitchOn, SwitchedOn, OperationEnabled, QuickStopActive,
  FaultReactionActive, Fault, Unknown,
};
State decode(uint16_t statusword);
const char* stateName(State state);
// The statusword a drive in `state` reports (simulated drives; voltage enabled, remote set)
uint16_t statusword(State state);

// Controlword commands (bits 0..3, 7)
enum Control : uint16_t {
  CW_SHUTDOWN = 0x0006, CW_SWITCH_ON = 0x0007, CW_ENABLE_OPERATION = 0x000F, CW_DISABLE_VOLTAGE = 0x0000,
  CW_QUICK_STOP = 0x0002, CW_FAULT_RESET = 0x0080,
  CW_NEW_SETPOINT = 0x0010, CW_CHANGE_IMMEDIATELY = 0x0020, CW_HALT = 0x0100,
};
// Statusword bits
enum Status : uint16_t { SW_VOLTAGE_ENABLED = 0x0010, SW_WARNING = 0x0080, SW_REMOTE = 0x0200,
                         SW_TARGET_REACHED = 0x0400, SW_SETPOINT_ACK = 0x1000 };

// The state a controlword leads to from `from` (simulated drives; the transitions of CiA 402 fig. 6)
State transition(State from, uint16_t controlword);

}  // namespace motorlab::cia402

#endif  // MOTORLAB_DRIVERS_CANOPEN_CIA402_H
