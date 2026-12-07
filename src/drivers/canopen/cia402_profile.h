// The translation layer of a CANopen drive: everything that differs between drive families while
// the flow (core/lifecycle.h), the CiA 402 power state machine and CANopen itself stay the same.
// One profile object answers, both ways (the host's drive device uses it, and so does the simulated
// drive, so they cannot disagree):
//
//   modes      which mode of operation a Command needs; what each mode does with its targets
//   values     how position / velocity / torque / limits are stored (ScaledInt, Float32, ...)
//   PDOs       the layout (mapped by the host over SDO, or the drive's factory mapping), and which
//              RPDOs carry a command in each mode
//   identity   where the rated torque is, setup writes at configure, the simulated dictionary
//
// Built in (the device's "profile"):
//   "cia402"      standard CiA 402: CSP / CSV / CST / PP / PV, counts per rad, per-mille torque;
//                 keys counts_per_rad, velocity_per_rad_s, rated_torque (else 0x6076)
//   "dm_canopen"  Damiao motors with the CANopen firmware: float32 SI values, modes 1..6 (1 position,
//                 2 position + speed, 3 position + speed + torque, 4 velocity, 5 velocity + torque,
//                 6 torque), 16-bit mode objects, factory PDOs (RPDO1 6040/6060/6071, RPDO2 60FF/607A,
//                 TPDO1 6041/6061/6077, TPDO2 606C/6064), rated torque 0x2002:03; key torque_ramp
// A new vendor: derive from Cia402Profile (or StandardCia402) and registerCia402Profile("name", ...).

#ifndef MOTORLAB_DRIVERS_CANOPEN_CIA402_PROFILE_H
#define MOTORLAB_DRIVERS_CANOPEN_CIA402_PROFILE_H

#include "core/types.h"
#include "drivers/canopen/cia402.h"
#include "drivers/canopen/value_codec.h"

#include <nlohmann/json.hpp>

#include <functional>
#include <map>
#include <optional>
#include <string>
#include <vector>

namespace motorlab::cia402 {

// What a command asks the drive for, in SI (unset: the object is left at 0)
struct Targets {
  std::optional<double> position, velocity, torque;
  std::optional<double> profile_velocity;  // a separate object written over SDO when it changes (PP)
};

// An SDO write at configure
struct Setting {
  uint16_t index;
  uint8_t sub;
  uint32_t raw;
  int size;
};

// An object of the simulated drive's dictionary
struct SimObject {
  uint16_t index;
  uint8_t sub;
  uint32_t value;
  int size;
  bool writable;
};

class Cia402Profile {
public:
  virtual ~Cia402Profile() = default;
  virtual std::string name() const = 0;

  // ---- modes ----
  virtual int modeFor(const Command& command) const = 0;
  virtual std::vector<int> modes() const = 0;           // the ones the drive has
  virtual int modeBits() const { return 8; }             // 0x6060 / 0x6061
  virtual bool modeInPdo() const { return false; }       // the mode travels in an RPDO: no SDO switch
  virtual bool hostTorque(int mode) const = 0;           // the host computes the torque (impedance)
  virtual bool setpointHandshake(int mode) const { return mode == PROFILE_POSITION; }  // PP new-setpoint bit
  virtual std::string modeName(int mode) const { return opModeName(mode); }
  // The command's targets in this mode (tau: the torque the host computed for torque modes)
  virtual Targets targets(const Command& command, int mode, double tau) const = 0;
  // The other way (the simulated drive): what the drive does with its target objects in this mode
  virtual Command interpret(int mode, double position, double velocity, double torque, double max_torque,
                            double profile_velocity) const = 0;

  // ---- values ----
  virtual const canopen::ValueCodec& position() const = 0;
  virtual const canopen::ValueCodec& velocity() const = 0;
  virtual const canopen::ValueCodec& torque() const = 0;        // 6071 / 6077
  virtual const canopen::ValueCodec& maxTorque() const = 0;     // 6072
  virtual const canopen::ValueCodec& acceleration() const = 0;  // 6083 / 6084
  virtual const canopen::ValueCodec& profileVelocity() const { return velocity(); }  // 6081
  // The rated torque, when the torque codec depends on it
  virtual void setRatedTorque(double newton_metres) { rated_torque_ = newton_metres; }
  double ratedTorque() const { return rated_torque_; }
  virtual std::optional<std::pair<uint16_t, uint8_t>> ratedTorqueObject() const = 0;
  virtual double decodeRatedTorque(uint32_t raw) const = 0;

  // ---- PDOs ----
  virtual std::vector<canopen::PdoEntry> rpdo(int n) const = 0;  // n = 1..4; empty: not used
  virtual std::vector<canopen::PdoEntry> tpdo(int n) const = 0;
  virtual bool factoryMapped() const { return false; }  // true: keep the drive's mapping, set only transmission
  virtual std::vector<int> rpdosFor(int mode) const = 0;  // in sending order

  // ---- identity, setup ----
  virtual uint32_t deviceType() const { return 0x00020192; }
  virtual std::vector<Setting> setup(const nlohmann::json& config) const { (void)config; return {}; }
  virtual std::vector<SimObject> simulatedObjects() const { return {}; }  // vendor objects of the simulated drive

protected:
  double rated_torque_ = 1.0;
};

// Standard CiA 402 (counts, per-mille torque, cyclic and profile modes, PDOs mapped by the host)
class StandardCia402 : public Cia402Profile {
public:
  explicit StandardCia402(const nlohmann::json& config);
  std::string name() const override { return "cia402"; }
  int modeFor(const Command& command) const override;
  std::vector<int> modes() const override;
  bool hostTorque(int mode) const override { return mode == CYCLIC_TORQUE; }
  Targets targets(const Command& command, int mode, double tau) const override;
  Command interpret(int mode, double position, double velocity, double torque, double max_torque,
                    double profile_velocity) const override;
  const canopen::ValueCodec& position() const override { return position_; }
  const canopen::ValueCodec& velocity() const override { return velocity_; }
  const canopen::ValueCodec& torque() const override { return torque_; }
  const canopen::ValueCodec& maxTorque() const override { return max_torque_; }
  const canopen::ValueCodec& acceleration() const override { return velocity_; }
  void setRatedTorque(double nm) override;
  std::optional<std::pair<uint16_t, uint8_t>> ratedTorqueObject() const override { return std::make_pair(uint16_t(RATED_TORQUE), uint8_t(0)); }
  double decodeRatedTorque(uint32_t raw) const override { return raw / 1000.0; }  // mN m
  std::vector<canopen::PdoEntry> rpdo(int n) const override;
  std::vector<canopen::PdoEntry> tpdo(int n) const override;
  std::vector<int> rpdosFor(int mode) const override;

protected:
  canopen::ScaledInt position_, velocity_, torque_, max_torque_;
};

// Damiao motors with the CANopen firmware (dm-canopen manual, dm_slave.eds)
class DmCanopen : public Cia402Profile {
public:
  enum DmMode : int { POSITION = 1, POSITION_SPEED = 2, POSITION_SPEED_TORQUE = 3, VELOCITY = 4, VELOCITY_TORQUE = 5, TORQUE = 6 };
  explicit DmCanopen(const nlohmann::json& config);
  std::string name() const override { return "dm_canopen"; }
  int modeFor(const Command& command) const override;
  std::vector<int> modes() const override { return {1, 2, 3, 4, 5, 6}; }
  int modeBits() const override { return 16; }
  bool modeInPdo() const override { return true; }
  bool hostTorque(int mode) const override { return mode == TORQUE; }
  bool setpointHandshake(int) const override { return false; }
  std::string modeName(int mode) const override;
  Targets targets(const Command& command, int mode, double tau) const override;
  Command interpret(int mode, double position, double velocity, double torque, double max_torque,
                    double profile_velocity) const override;
  const canopen::ValueCodec& position() const override { return f32_; }
  const canopen::ValueCodec& velocity() const override { return f32_; }
  const canopen::ValueCodec& torque() const override { return f32_; }
  const canopen::ValueCodec& maxTorque() const override { return f32_; }
  const canopen::ValueCodec& acceleration() const override { return f32_; }
  std::optional<std::pair<uint16_t, uint8_t>> ratedTorqueObject() const override { return std::make_pair(uint16_t(0x2002), uint8_t(3)); }
  double decodeRatedTorque(uint32_t raw) const override { return f32_.decode(raw); }
  std::vector<canopen::PdoEntry> rpdo(int n) const override;
  std::vector<canopen::PdoEntry> tpdo(int n) const override;
  bool factoryMapped() const override { return true; }
  std::vector<int> rpdosFor(int mode) const override;
  uint32_t deviceType() const override { return 0x00030000; }  // joint motor
  std::vector<Setting> setup(const nlohmann::json& config) const override;
  std::vector<SimObject> simulatedObjects() const override;

private:
  canopen::Float32 f32_;
  double default_speed_;  // rad/s for position moves without a speed
};

using ProfileFactory = std::function<std::unique_ptr<Cia402Profile>(const nlohmann::json& config)>;
void registerCia402Profile(const std::string& name, ProfileFactory factory);
std::vector<std::string> registeredCia402Profiles();
// config["profile"] (default "cia402"); nullptr if unknown
std::unique_ptr<Cia402Profile> makeCia402Profile(const nlohmann::json& config);

}  // namespace motorlab::cia402

#endif  // MOTORLAB_DRIVERS_CANOPEN_CIA402_PROFILE_H
