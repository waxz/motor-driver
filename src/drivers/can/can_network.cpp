#include "drivers/can/can_network.h"

#include "drivers/can/can_device.h"

#include <algorithm>
#include <iostream>
#include <thread>

namespace motorlab {

namespace {
uint32_t routeKey(uint32_t id, bool extended) { return extended ? (id | 0x80000000u) : id; }
}  // namespace

CanNetwork::CanNetwork(std::unique_ptr<CanBus> bus)
    : bus_(std::move(bus)), start_(std::chrono::steady_clock::now()), next_tick_(start_) {}

void CanNetwork::attach(CanDevice* device) {
  for (uint32_t id : device->receiveIds()) {
    auto& list = routes_[id];
    for (CanDevice* other : list) {
      if (other->protocol() != device->protocol()) {  // same protocol: they tell their frames apart
        std::cerr << "can: id 0x" << std::hex << id << std::dec << " is heard by both " << other->name() << " ("
                  << other->protocol() << ") and " << device->name() << " (" << device->protocol()
                  << "): check the ids / node numbers\n";
      }
    }
    list.push_back(device);
  }
}

void CanNetwork::detach(CanDevice* device) {
  for (auto& [id, list] : routes_) list.erase(std::remove(list.begin(), list.end(), device), list.end());
}

bool CanNetwork::send(const CanFrame& frame) { return bus_->send(frame); }

void CanNetwork::dispatch(CanFrame& frame) {
  frame.time = now();  // one clock for every device
  const auto it = routes_.find(routeKey(frame.id, frame.extended));
  if (it == routes_.end() || it->second.empty()) {
    ++unclaimed_;
    return;
  }
  for (CanDevice* d : it->second) d->onFrame(frame);
}

bool CanNetwork::waitUntil(const std::function<bool()>& done, double timeout) {
  const double deadline = now() + std::max(0.0, timeout);
  CanFrame f;
  while (!done()) {
    const double left = deadline - now();
    if (!bus_->receive(f, std::max(0.0, left))) return done();
    dispatch(f);
  }
  return true;
}

void CanNetwork::poll() {
  CanFrame f;
  while (bus_->receive(f, 0.0)) dispatch(f);
}

double CanNetwork::now() const {
  return std::chrono::duration<double>(std::chrono::steady_clock::now() - start_).count();
}

void CanNetwork::wait(double dt) {
  using clock = std::chrono::steady_clock;
  next_tick_ += std::chrono::duration_cast<clock::duration>(std::chrono::duration<double>(dt));
  if (next_tick_ < clock::now()) next_tick_ = clock::now();  // late: restart the cadence, no burst
  // Dispatch what arrives meanwhile (streamed PDOs, heartbeats), then sleep the rest
  const double until = std::chrono::duration<double>(next_tick_ - start_).count();
  waitUntil([&] { return now() >= until; }, until - now());
  std::this_thread::sleep_until(next_tick_);
}

}  // namespace motorlab
