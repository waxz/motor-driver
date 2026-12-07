// CAN adapter: the Damiao USB2CAN (serial) board through its vendor SDK, unchanged
// (u2can/include: SerialPort.h for the port, damiao.h for can_send_frame / CAN_Receive_Frame).
//
//   {"bus": "dm_u2can", "port": "/dev/ttyACM0", "baud": 921600}
//
// Built as motorlab_can_dm_u2can (a plugin, can_bus_plugin.h) when the SDK headers are found.

#include "drivers/can/can_bus_plugin.h"

#include "damiao.h"  // the vendor SDK (namespace damiao), as shipped

#include <nlohmann/json.hpp>

#include <fcntl.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <memory>
#include <string>

namespace {

double monotonic() {
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

speed_t baudConstant(int baud) {
  switch (baud) {
    case 115200: return B115200;
    case 230400: return B230400;
    case 460800: return B460800;
    case 921600: return B921600;
#ifdef B2000000
    case 2000000: return B2000000;
#endif
    default: return B921600;
  }
}

struct Adapter {
  std::unique_ptr<SerialPort> port;
  std::string name;
  motorlab_can_state state{};
};

int adapterSend(void* self, const motorlab_can_frame* f) {
  auto* a = static_cast<Adapter*>(self);
  damiao::can_send_frame out;  // the SDK's frame: 55 AA 1E 03 ...
  out.IDType = f->extended ? 1 : 0;
  out.canId = f->id;
  out.len = f->len > 8 ? 8 : f->len;
  std::memset(out.data, 0, sizeof out.data);
  std::memcpy(out.data, f->data, out.len);
  if (a->port->send(reinterpret_cast<uint8_t*>(&out), sizeof(out)) != ssize_t(sizeof(out))) {
    ++a->state.send_failures;
    std::snprintf(a->state.last_error, sizeof a->state.last_error, "serial write failed (adapter unplugged?)");
    return 0;
  }
  ++a->state.sent;
  return 1;
}

int adapterReceive(void* self, motorlab_can_frame* f, double timeout) {
  auto* a = static_cast<Adapter*>(self);
  const double deadline = monotonic() + std::max(0.0, timeout);
  bool first = true;
  while (true) {
    // the SDK parses frames out of its queue; ask it without waiting first (a frame may be queued)
    const double left = deadline - monotonic();
    a->port->set_timeout(first ? 0 : std::max(0, int(left * 1000.0 + 0.5)));
    first = false;
    damiao::CAN_Receive_Frame in;
    std::memset(&in, 0, sizeof in);
    a->port->recv(reinterpret_cast<uint8_t*>(&in), 0xAA, sizeof(damiao::CAN_Receive_Frame));
    if (in.FrameHeader == 0xAA && in.frameEnd == 0x55 && in.CMD == 0x11) {  // a received CAN frame
      f->id = in.canId;
      f->extended = in.canIde;
      f->len = uint8_t(std::min<int>(in.canDataLen, 8));
      f->fd = 0;
      std::memcpy(f->data, in.canData, 8);
      f->time = monotonic();
      ++a->state.received;
      return 1;
    }
    if (in.FrameHeader == 0xAA && in.CMD == 0xEE) {
      ++a->state.error_frames;
      std::snprintf(a->state.last_error, sizeof a->state.last_error, "adapter reports a communication error");
    }
    if (monotonic() >= deadline) return 0;
  }
}

const char* adapterName(void* self) { return static_cast<Adapter*>(self)->name.c_str(); }
void adapterState(void* self, motorlab_can_state* s) { *s = static_cast<Adapter*>(self)->state; }
void adapterClose(void* self) { delete static_cast<Adapter*>(self); }

}  // namespace

extern "C" MOTORLAB_CAN_PLUGIN_EXPORT int motorlab_can_plugin_open(const char* json, motorlab_can_bus_ops* ops,
                                                                  char* error, size_t error_size) {
  const nlohmann::json c = nlohmann::json::parse(json, nullptr, false);
  const std::string port = c.is_object() ? c.value("port", "/dev/ttyACM0") : "/dev/ttyACM0";
  const int baud = c.is_object() ? c.value("baud", 921600) : 921600;
  // The SDK's SerialPort exits the process when the port does not open: check first
  const int fd = ::open(port.c_str(), O_RDWR | O_NOCTTY);
  if (fd < 0) {
    std::snprintf(error, error_size, "cannot open %s: %s (plugged in? in the dialout group?)", port.c_str(),
                  std::strerror(errno));
    return 0;
  }
  ::close(fd);
  auto* a = new Adapter;
  a->port = std::make_unique<SerialPort>(port, baudConstant(baud), 0);
  a->name = "dm_u2can " + port + " (Damiao u2can SDK)";
  a->state.health = 0;
  ops->abi = MOTORLAB_CAN_PLUGIN_ABI;
  ops->self = a;
  ops->send = adapterSend;
  ops->receive = adapterReceive;
  ops->name = adapterName;
  ops->state = adapterState;
  ops->close = adapterClose;
  return 1;
}
