# Device drivers: one flow, bound to a translation and a transport

Every device (motor, servo, encoder, I/O node), on every bus, is put together the same way. Control
code only sees the unified API at the top.

```text
 ActuatorDriver / SensorDriver        core/actuator.h, core/sensor.h: what control code uses
            ▲
 the FLOW (standard, protocol-free)   core/lifecycle.h
   Offline ─connect→ Standby ─start→ Operational ─stop→ Standby;  any ─fault→ Fault ─reset→ Standby;
   lost (no reply) → Offline;  close → Offline
   Calls the steps the device binds: probe · configure · start · stop · clearFault · health
            ▲ bound by
 the DEVICE (one class per protocol)  drivers/can/can_device.h: CanActuator / CanSensor / CanDevice
   DamiaoMotor · Cia402Drive · Cia406Encoder · CanOpenDevice
   Implements the steps and the exchanges (transact / poll / sample) using:
            ├── the TRANSLATION       what the data means: unified values ↔ protocol values
            │     Damiao: damiao_can.h (frames ↔ Command / Feedback)
            │     CANopen drives: cia402_profile.h ("cia402" standard, "dm_canopen", ...)
            │     values: value_codec.h (ScaledInt, Float32, Float16Hi)
            └── the TRANSPORT         the hardware SDK layer
                  CanNetwork (routing by id, one clock) → CanBus adapter: socketcan, dm_u2can,
                  dm_u2canfd, dm_usb2can, shm, sim, or any board's SDK (drivers/can/adapters)
```

Each layer is chosen by config:

```json
{"bus": {"bus": "dm_u2canfd", "channel": 0},                       // transport
 "devices": [{"protocol": "cia402", "profile": "dm_canopen",        // device + translation
              "name": "knee", "node": 3}]}
```

## The flow (`core/lifecycle.h`)

| state | meaning | motor | sensor / node |
|---|---|---|---|
| Offline | not reached, or lost | — | — |
| Configuring | probe ok, being configured | transient | transient |
| Standby | configured, output off | no torque; setpoints may be taken | not streaming |
| Starting / Stopping | the start / stop step is running | transient | transient |
| Operational | output on | torque on, commands act | streaming |
| Fault | the device reports a fault | nothing is commanded until reset | — |

**Requests:**
- `connect()`: Offline → Standby (probe, configure). `CanSystem::open` does this for every device.
- `start()`: Standby → Operational. From Fault it resets first, unless auto-reset is off.
- `stop()`: Operational → Standby.
- `reset()`: Fault → Standby.
- `close()`: any state → Offline, turning the output off first.

**The device's own report** (`health()`, after every exchange) also moves the flow:
- a fault → Fault;
- no reply for `lost_after` s (0.5 by default) → Offline;
- the output dropped by the device itself (for example a drive's command timeout) → Standby.

**The public calls go through the flow:**
- `CanActuator::send` is refused (`rejected`, nothing on the bus) when the device is Offline or in
  Fault.
- `enable()` is `start()` and `disable()` is `stop()`.
- Every transition is kept with its reason: `lifecycle().history()`, plus `onTransition` observers.
- Sensors and nodes start right after connecting (`autostart`); motors never do.

What each device binds:

| step | Damiao (MIT firmware) | CiA 402 drive (any profile) | CiA 406 encoder / CANopen node |
|---|---|---|---|
| probe | a refresh is answered | 0x1000, name, rated torque (profile's object) | 0x1000, name, resolution |
| configure | read CTRL_MODE | PDOs (mapped, or factory mapping switched on), profile setup writes, heartbeat, NMT start | TPDO, heartbeat |
| start | enable frame, reply says enabled | shutdown → switch on → enable operation (targets set to the present state first) | NMT operational |
| stop | disable frame | shutdown | NMT pre-operational |
| clearFault | clear-error frame | fault reset (bit 7 edge) | — |
| health | state nibble (8–E faults), reply present | statusword, heartbeat, reply present | heartbeat, EMCY |

## The translation

The translation is stateless and runs in both directions, so the host's device and the simulated
device use the same code and can't disagree.
- **Damiao** ([damiao/damiao_can.h](damiao/damiao_can.h)):
  - `commandFrame`, `parseReply` for the host;
  - `decodeRequest`, `feedbackFrame` for simulated motors.
- **CANopen drives** ([canopen/cia402_profile.h](canopen/cia402_profile.h)): one profile holds what
  differs between drive families.
  - **Modes:** `modeFor(Command)` picks the mode. `targets(...)` gives what to send, and
    `interpret(...)` gives what the drive does with it (used by the simulated drive).
  - **Values:** a codec per quantity (`position()`, `velocity()`, `torque()`, ...).
  - **PDOs:** the layout (`rpdo(n)`, `tpdo(n)`), whether the drive is `factoryMapped()`, and which
    RPDOs to send in each mode (`rpdosFor(mode)`).
  - **Identity:** the rated-torque object, `setup()` writes, and the objects of the simulated drive.
  - **`"cia402"`:** standard CSP/CSV/CST/PP/PV, counts per rad, per-mille torque, PDOs mapped by the host.
  - **`"dm_canopen"`:** Damiao's CANopen firmware (dm-canopen manual and `dm_slave.eds`):
    - float32 SI values;
    - modes 1–6, sent with the command in RPDO1;
    - 16-bit mode objects;
    - the factory PDOs;
    - rated torque at 0x2002:03, and the torque ramp set at configure.
- **Value codecs** ([canopen/value_codec.h](canopen/value_codec.h)): `ScaledInt`, `Float32`, `Float16Hi`.

## The transport

See [can/adapters/README.md](can/adapters/README.md). An adapter maps one interface onto `CanBus`:
the kernel's SocketCAN, a vendor SDK used as shipped, shared memory, or the in-process simulation.
`CanNetwork` routes received frames to devices by CAN id, and gives every device the same clock.

## Extending

**A new USB2CAN board:** write an adapter on its SDK (5 functions, plain C, loaded by name).
Nothing else changes. See [can/adapters/README.md](can/adapters/README.md) and
[examples/can/loopback_adapter.cpp](../examples/can/loopback_adapter.cpp).

**A new CANopen servo vendor:** usually only a profile.

```cpp
class AcmeServo : public cia402::StandardCia402 {        // or derive from Cia402Profile
 public:
  using StandardCia402::StandardCia402;
  std::string name() const override { return "acme"; }
  std::vector<canopen::PdoEntry> tpdo(int n) const override { ... }   // its fixed layout
  bool factoryMapped() const override { return true; }
  std::vector<cia402::Setting> setup(const nlohmann::json&) const override { return {{0x2010, 0, 1, 1}}; }
};
cia402::registerCia402Profile("acme", [](const nlohmann::json& c) { return std::make_unique<AcmeServo>(c); });
// config: {"protocol": "cia402", "profile": "acme", "node": 5}
```

The flow, the power state machine, SDO/PDO/NMT, the simulated drive and the tests come with it. To
test the new profile without hardware, run it on the `sim` bus: the simulated drive follows the
profile (`DmCanopen` is the worked example).

**A new protocol** (another motor brand's own CAN frames): one device class and one translation.

```cpp
class AcmeMotor : public CanActuator {
  // translation: acme_can.h with encode(Command) -> CanFrame, decode(CanFrame) -> Feedback (stateless)
  // flow steps: how this motor is probed, enabled, disabled, reset, and how it reports faults
  bool probe(std::string& why) override;      bool configure(std::string& why) override;
  bool start(std::string& why) override;      void stop() override;
  bool clearFault(std::string& why) override; Health health() override;
  // exchanges
  Feedback transact(const Command& c) override;   // encode, send, wait for the reply, decode
  Feedback poll() override;
  // routing
  std::vector<uint32_t> receiveIds() const override; void onFrame(const CanFrame& f) override;
};
registerCanDevice("acme", [](const nlohmann::json& e, CanNetwork& net) { return std::make_unique<AcmeMotor>(...); });
```

[damiao/damiao_can_driver.cpp](damiao/damiao_can_driver.cpp) is a complete example in about 200 lines.

**A new kind of device** (IMU, force sensor, I/O): derive from `CanSensor` (and implement
`sample()`) or from `CanDevice`. The flow is the same; `autostart()` says whether it streams once
connected.

**A new simulated device:** derive from `SimCanNode` (`sim/sim_can_bus.h`), or from
`SimCanOpenNode` for CANopen, which provides the object dictionary, SDO, PDOs and NMT. Use the same
translation as the host's device.

## Tests

- `motorlab_lifecycle_check`: the flow alone, with scripted steps. Covers every transition, refused
  requests, faults, loss, reset and close.
- `motorlab_can_check`: the whole stack on simulated devices:
  - Damiao;
  - CiA 402 (`cia402` and `dm_canopen`) and CiA 406;
  - the flow's states on real exchanges (fault → refused commands → reset; lost → offline);
  - adapters, and the simulation in another process.
