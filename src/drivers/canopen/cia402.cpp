#include "drivers/canopen/cia402.h"

namespace motorlab::cia402 {

const char* opModeName(int mode) {
  switch (mode) {
    case NO_MODE: return "none";
    case PROFILE_POSITION: return "profile position";
    case PROFILE_VELOCITY_MODE: return "profile velocity";
    case PROFILE_TORQUE: return "profile torque";
    case HOMING: return "homing";
    case CYCLIC_POSITION: return "cyclic synchronous position";
    case CYCLIC_VELOCITY: return "cyclic synchronous velocity";
    case CYCLIC_TORQUE: return "cyclic synchronous torque";
  }
  return "vendor specific";
}

State decode(uint16_t sw) {
  if ((sw & 0x4F) == 0x00) return State::NotReadyToSwitchOn;
  if ((sw & 0x4F) == 0x40) return State::SwitchOnDisabled;
  if ((sw & 0x6F) == 0x21) return State::ReadyToSwitchOn;
  if ((sw & 0x6F) == 0x23) return State::SwitchedOn;
  if ((sw & 0x6F) == 0x27) return State::OperationEnabled;
  if ((sw & 0x6F) == 0x07) return State::QuickStopActive;
  if ((sw & 0x4F) == 0x0F) return State::FaultReactionActive;
  if ((sw & 0x4F) == 0x08) return State::Fault;
  return State::Unknown;
}

const char* stateName(State s) {
  switch (s) {
    case State::NotReadyToSwitchOn: return "not ready to switch on";
    case State::SwitchOnDisabled: return "switch on disabled";
    case State::ReadyToSwitchOn: return "ready to switch on";
    case State::SwitchedOn: return "switched on";
    case State::OperationEnabled: return "operation enabled";
    case State::QuickStopActive: return "quick stop active";
    case State::FaultReactionActive: return "fault reaction active";
    case State::Fault: return "fault";
    case State::Unknown: break;
  }
  return "unknown";
}

uint16_t statusword(State s) {
  switch (s) {
    case State::NotReadyToSwitchOn: return 0x0000;
    case State::SwitchOnDisabled: return 0x0240;
    case State::ReadyToSwitchOn: return 0x0231;
    case State::SwitchedOn: return 0x0233;
    case State::OperationEnabled: return 0x0237;
    case State::QuickStopActive: return 0x0217;
    case State::FaultReactionActive: return 0x021F;
    case State::Fault: return 0x0218;
    case State::Unknown: break;
  }
  return 0x0000;
}

State transition(State from, uint16_t cw) {
  if (from == State::Fault || from == State::FaultReactionActive) {
    return (from == State::Fault && (cw & CW_FAULT_RESET)) ? State::SwitchOnDisabled : from;
  }
  if (from == State::NotReadyToSwitchOn) return State::SwitchOnDisabled;
  if ((cw & 0x82) == 0x00) {  // disable voltage
    return State::SwitchOnDisabled;
  }
  if ((cw & 0x86) == 0x02) {  // quick stop
    return from == State::OperationEnabled ? State::QuickStopActive
                                           : (from == State::QuickStopActive ? from : State::SwitchOnDisabled);
  }
  if ((cw & 0x87) == 0x06) {  // shutdown
    return from == State::QuickStopActive ? from : State::ReadyToSwitchOn;
  }
  if ((cw & 0x8F) == 0x07) {  // switch on / disable operation
    if (from == State::ReadyToSwitchOn || from == State::OperationEnabled) return State::SwitchedOn;
    return from;
  }
  if ((cw & 0x8F) == 0x0F) {  // enable operation (from ready: 3 + 4 at once)
    if (from == State::SwitchedOn || from == State::ReadyToSwitchOn || from == State::QuickStopActive) {
      return State::OperationEnabled;
    }
    return from;
  }
  return from;
}

}  // namespace motorlab::cia402
