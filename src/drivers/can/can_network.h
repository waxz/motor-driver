// One CAN bus shared by the devices on it. The network owns the bus and the clock; devices (Damiao
// motors, CANopen servos and encoders, ...) attach to it with the CAN ids they listen to, and every
// received frame goes to the device(s) listening on its id.
//
// Single-threaded and request / reply shaped: a device sends a frame, then waits for its answer with
// waitUntil(); everything else that arrives meanwhile (other devices' replies, streamed PDOs,
// heartbeats) is dispatched to its owner on the way, so nothing is lost or misrouted.
//
//   CanNetwork net(openCanBus(config));
//   net.attach(&device);                          // device.receiveIds() -> routing
//   net.send(frame);
//   net.waitUntil([&] { return device.answered(); }, 0.004);

#ifndef MOTORLAB_DRIVERS_CAN_CAN_NETWORK_H
#define MOTORLAB_DRIVERS_CAN_CAN_NETWORK_H

#include "drivers/can/can_bus.h"

#include <chrono>
#include <functional>
#include <map>
#include <memory>
#include <vector>

namespace motorlab {

class CanDevice;

class CanNetwork {
public:
  explicit CanNetwork(std::unique_ptr<CanBus> bus);

  CanBus& bus() { return *bus_; }
  std::string name() const { return bus_->name(); }

  // Routing: the device gets every frame whose id is in its receiveIds()
  void attach(CanDevice* device);
  void detach(CanDevice* device);

  bool send(const CanFrame& frame);
  // Receives and dispatches until done() is true or `timeout` s passed; true if done()
  bool waitUntil(const std::function<bool()>& done, double timeout);
  // Dispatches what is waiting, without blocking
  void poll();

  double now() const;    // s since the network opened (monotonic)
  void wait(double dt);  // a control loop's pace: sleeps to `dt` after the previous wait, dispatching meanwhile

  uint64_t unclaimed() const { return unclaimed_; }  // frames no device listens to

private:
  void dispatch(CanFrame& frame);

  std::unique_ptr<CanBus> bus_;
  std::map<uint32_t, std::vector<CanDevice*>> routes_;  // standard ids; extended ids | 0x80000000
  std::chrono::steady_clock::time_point start_;
  std::chrono::steady_clock::time_point next_tick_;
  uint64_t unclaimed_ = 0;
};

}  // namespace motorlab

#endif  // MOTORLAB_DRIVERS_CAN_CAN_NETWORK_H
