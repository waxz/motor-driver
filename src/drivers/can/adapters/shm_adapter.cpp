// CAN adapter: a CAN bus in shared memory (shm_can_ring.h). The robot program's side of a simulated
// bus run by another process (motorlab_can_sim_server, or any simulator writing the same layout):
// the program cannot tell it from hardware, it only changes the "bus" line.
//
//   {"bus": "shm", "name": "motorlab_can", "wait": 2.0}
//     name     the segment (/dev/shm/<name>)
//     wait     s to wait for the simulator to create it
//     create   true: create the segment here (then the simulator attaches); default false
//     capacity frames in the ring when creating (default 4096)

#include "drivers/can/adapters/shm_can_ring.h"

#include <nlohmann/json.hpp>

#include <chrono>
#include <cstdio>

namespace {

double monotonic() {
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

struct Adapter {
  motorlab::shm::Ring ring;
  std::string name;
  motorlab_can_state state{};
};

int adapterSend(void* self, const motorlab_can_frame* f) {
  auto* a = static_cast<Adapter*>(self);
  if (a->ring.closed()) {
    ++a->state.send_failures;
    std::snprintf(a->state.last_error, sizeof a->state.last_error, "the simulator closed the bus");
    a->state.health = 4;
    return 0;
  }
  a->ring.write(*f);
  ++a->state.sent;
  return 1;
}

int adapterReceive(void* self, motorlab_can_frame* f, double timeout) {
  auto* a = static_cast<Adapter*>(self);
  if (!a->ring.read(*f, timeout)) return 0;
  f->time = monotonic();
  ++a->state.received;
  return 1;
}

const char* adapterName(void* self) { return static_cast<Adapter*>(self)->name.c_str(); }

void adapterState(void* self, motorlab_can_state* s) {
  auto* a = static_cast<Adapter*>(self);
  a->state.error_frames = a->ring.overruns();  // frames lost by falling behind
  if (a->ring.overruns() && !a->state.last_error[0]) {
    std::snprintf(a->state.last_error, sizeof a->state.last_error, "frames lost: the reader fell behind the ring");
  }
  *s = a->state;
}

void adapterClose(void* self) { delete static_cast<Adapter*>(self); }

}  // namespace

extern "C" MOTORLAB_CAN_PLUGIN_EXPORT int motorlab_can_plugin_open(const char* json, motorlab_can_bus_ops* ops,
                                                                  char* error, size_t error_size) {
  const nlohmann::json c = nlohmann::json::parse(json, nullptr, false);
  const auto get = [&](const char* k, auto def) { return c.is_object() ? c.value(k, def) : def; };
  auto* a = new Adapter;
  std::string why;
  if (!a->ring.attach(get("name", std::string("motorlab_can")), get("create", false), get("capacity", 4096u),
                      get("wait", 2.0), why)) {
    std::snprintf(error, error_size, "%s", why.c_str());
    delete a;
    return 0;
  }
  a->name = "shm " + a->ring.name();
  a->state.health = 1;
  ops->abi = MOTORLAB_CAN_PLUGIN_ABI;
  ops->self = a;
  ops->send = adapterSend;
  ops->receive = adapterReceive;
  ops->name = adapterName;
  ops->state = adapterState;
  ops->close = adapterClose;
  return 1;
}
