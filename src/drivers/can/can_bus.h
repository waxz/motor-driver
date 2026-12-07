// A CAN bus, whatever carries it: the unified transport API. Every interface is an adapter (a plugin,
// can_bus_plugin.h, drivers/can/adapters/) that maps it onto this API, its own API / SDK kept as it is:
//
//   {"bus": "socketcan", "interface": "can0"}                    Linux SocketCAN: Jetson Orin NX, kernel USB-CAN
//   {"bus": "dm_u2can", "port": "/dev/ttyACM0"}                  Damiao USB2CAN through its u2can SDK
//   {"bus": "dm_u2canfd", "channel": 0, "bitrate": 1000000}      Damiao USB2CANFD through libdm_device
//   {"bus": "dm_usb2can", "port": "/dev/ttyACM0"}                Damiao USB2CAN, motorlab's own serial code
//   {"bus": "shm", "name": "robot_sim"}                          shared memory: the simulation in another
//                                                                process (motorlab_can_sim_server)
//   {"bus": "sim"}                                               simulated devices in this process
//   {"bus": "<name>", ...}  -> motorlab_can_<name>.so / .dll;   {"library": "<path>", ...} -> that file
// registerCanBus() still adds an in-process bus by name (it is looked up before the adapters).
//
//   auto bus = openCanBus(config);
//   bus->send({.id = 0x01, .len = 8, .data = {...}});
//   CanFrame reply;
//   if (bus->receive(reply, 0.002)) ...                          // waits up to 2 ms

#ifndef MOTORLAB_DRIVERS_CAN_CAN_BUS_H
#define MOTORLAB_DRIVERS_CAN_CAN_BUS_H

#include <nlohmann/json.hpp>

#include <array>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

namespace motorlab {

struct CanFrame {
  uint32_t id = 0;
  uint8_t len = 8;
  std::array<uint8_t, 8> data{};
  bool extended = false;
  double time = 0.0;  // s, when it was received (the bus's clock); 0 for frames to send
};

// The controller's state and counters (what `ip -details -statistics link show can0` shows)
struct CanBusState {
  enum Health { Unknown, Active, Warning, Passive, BusOff };
  Health health = Unknown;
  uint64_t sent = 0, received = 0;
  uint64_t send_failures = 0;  // frames the transport refused (buffer full, bus-off, unplugged)
  uint64_t error_frames = 0;   // error frames seen (SocketCAN)
  std::string last_error;      // the latest problem in words, empty if none
};
const char* canHealthName(CanBusState::Health health);

class CanBus {
public:
  virtual ~CanBus() = default;
  virtual bool send(const CanFrame& frame) = 0;
  // The next received data frame, waiting up to `timeout` s; false if none came
  virtual bool receive(CanFrame& frame, double timeout) = 0;
  virtual std::string name() const = 0;
  virtual CanBusState state() const { return {}; }
  // Drops what is waiting (stale replies)
  virtual void flush() {
    CanFrame f;
    while (receive(f, 0.0)) {
    }
  }
};

using CanBusFactory = std::function<std::unique_ptr<CanBus>(const nlohmann::json& config)>;
void registerCanBus(const std::string& name, CanBusFactory factory);
std::vector<std::string> registeredCanBuses();
// config["bus"] names the transport; nullptr (reason on stderr) if unknown or it fails to open
std::unique_ptr<CanBus> openCanBus(const nlohmann::json& config);

}  // namespace motorlab

#endif  // MOTORLAB_DRIVERS_CAN_CAN_BUS_H
