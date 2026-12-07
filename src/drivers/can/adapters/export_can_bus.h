// For adapters written in C++ against motorlab's CanBus class: exports one as a plugin
// (can_bus_plugin.h), so the adapter only implements send / receive / name / state.
//
//   class AcmeBus : public motorlab::CanBus { ... };                         // on the vendor SDK
//   std::unique_ptr<motorlab::CanBus> openAcme(const nlohmann::json& config); // nullptr: why on stderr
//   MOTORLAB_CAN_EXPORT_BUS(openAcme)
//
// Header-only: the plugin needs nothing else from motorlab.

#ifndef MOTORLAB_DRIVERS_CAN_ADAPTERS_EXPORT_CAN_BUS_H
#define MOTORLAB_DRIVERS_CAN_ADAPTERS_EXPORT_CAN_BUS_H

#include "drivers/can/can_bus.h"
#include "drivers/can/can_bus_plugin.h"

#include <nlohmann/json.hpp>

#include <cstdio>
#include <cstring>
#include <memory>
#include <string>

namespace motorlab::adapter {

struct Exported {
  std::unique_ptr<CanBus> bus;
  std::string name;
};

inline int send(void* self, const motorlab_can_frame* f) {
  CanFrame out;
  out.id = f->id, out.len = f->len > 8 ? 8 : f->len, out.extended = f->extended != 0;
  std::memcpy(out.data.data(), f->data, out.len);
  return static_cast<Exported*>(self)->bus->send(out) ? 1 : 0;
}

inline int receive(void* self, motorlab_can_frame* f, double timeout) {
  CanFrame in;
  if (!static_cast<Exported*>(self)->bus->receive(in, timeout)) return 0;
  f->id = in.id, f->len = in.len, f->extended = in.extended ? 1 : 0, f->fd = 0, f->brs = 0, f->time = in.time;
  std::memcpy(f->data, in.data.data(), 8);
  return 1;
}

inline const char* name(void* self) { return static_cast<Exported*>(self)->name.c_str(); }

inline void state(void* self, motorlab_can_state* s) {
  const CanBusState b = static_cast<Exported*>(self)->bus->state();
  s->health = int(b.health);
  s->sent = b.sent, s->received = b.received, s->send_failures = b.send_failures, s->error_frames = b.error_frames;
  std::snprintf(s->last_error, sizeof s->last_error, "%s", b.last_error.c_str());
}

inline void close(void* self) { delete static_cast<Exported*>(self); }

inline int exportBus(std::unique_ptr<CanBus> bus, motorlab_can_bus_ops* ops, char* error, size_t error_size) {
  if (!bus) {
    std::snprintf(error, error_size, "the bus did not open (the reason is above)");
    return 0;
  }
  auto* e = new Exported{std::move(bus), {}};
  e->name = e->bus->name();
  ops->abi = MOTORLAB_CAN_PLUGIN_ABI;
  ops->self = e;
  ops->send = send;
  ops->receive = receive;
  ops->name = name;
  ops->state = state;
  ops->close = close;
  return 1;
}

}  // namespace motorlab::adapter

#define MOTORLAB_CAN_EXPORT_BUS(open_function)                                                                    \
  extern "C" MOTORLAB_CAN_PLUGIN_EXPORT int motorlab_can_plugin_open(const char* json, motorlab_can_bus_ops* ops, \
                                                                    char* error, size_t error_size) {            \
    const nlohmann::json config = nlohmann::json::parse(json, nullptr, false);                                  \
    return motorlab::adapter::exportBus(open_function(config.is_object() ? config : nlohmann::json::object()), \
                                        ops, error, error_size);                                               \
  }

#endif  // MOTORLAB_DRIVERS_CAN_ADAPTERS_EXPORT_CAN_BUS_H
