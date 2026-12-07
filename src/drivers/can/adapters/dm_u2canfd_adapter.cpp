// CAN adapter: the Damiao USB2CANFD / USB2CANFD-DUAL boards through their vendor library, unchanged
// (u2canfd: libdm_device.so / dm_device.dll, include/protocol/pub_user.h).
//
//   {"bus": "dm_u2canfd",
//    "device": "usb2canfd",        "usb2canfd" | "usb2canfd_dual"
//    "serial": "",                 the board's serial number (empty: the index-th board found)
//    "index": 0,
//    "channel": 0,                 0, or 1 on the dual board (one bus per channel)
//    "bitrate": 1000000, "data_bitrate": 5000000, "fd": true,
//    "sample_point": 0.75, "data_sample_point": 0.75}
//
// The library delivers received frames on its own thread through a callback without a user pointer:
// each opened board gets one of a few fixed callback slots, and frames are queued per channel for
// receive(). Built as motorlab_can_dm_u2canfd (a plugin, can_bus_plugin.h) when the SDK is found.

#include "drivers/can/can_bus_plugin.h"

#include <cstddef>
#include <cstdint>

#include "protocol/pub_user.h"  // the vendor library's API, as shipped

#include <nlohmann/json.hpp>

#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <cstdio>
#include <cstring>
#include <deque>
#include <map>
#include <mutex>
#include <string>

namespace {

double monotonic() {
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

struct Channel;

// One opened board: shared by its channels' buses
struct Board {
  device_handle* dev = nullptr;
  int slot = -1;
  std::map<uint8_t, Channel*> channels;
};

struct Channel {
  Board* board = nullptr;
  uint8_t channel = 0;
  bool fd = true;
  std::string name;
  std::mutex mutex;
  std::condition_variable arrived;
  std::deque<motorlab_can_frame> queue;
  motorlab_can_state state{};
};

std::mutex g_mutex;  // the library handle, the boards, the slots
damiao_handle* g_handle = nullptr;
constexpr int kSlots = 4;
Board* g_slots[kSlots] = {nullptr, nullptr, nullptr, nullptr};

template <int Slot>
void onReceive(usb_rx_frame_t* frame) {
  std::lock_guard<std::mutex> lock(g_mutex);
  Board* b = g_slots[Slot];
  if (!b) return;
  const auto it = b->channels.find(frame->head.channel);
  if (it == b->channels.end()) return;
  Channel* c = it->second;
  motorlab_can_frame f{};
  f.id = frame->head.can_id;
  f.extended = frame->head.ext;
  f.fd = frame->head.canfd;
  f.brs = frame->head.brs;
  f.len = uint8_t(std::min<int>(frame->head.dlc, 8));  // dlc codes 9..15 are FD lengths; classic CAN here
  std::memcpy(f.data, frame->payload, f.len);
  f.time = monotonic();
  {
    std::lock_guard<std::mutex> q(c->mutex);
    c->queue.push_back(f);
    if (c->queue.size() > 4096) c->queue.pop_front();
    ++c->state.received;
  }
  c->arrived.notify_one();
}

template <int Slot>
void onError(usb_rx_frame_t* frame) {
  std::lock_guard<std::mutex> lock(g_mutex);
  Board* b = g_slots[Slot];
  if (!b) return;
  const auto it = b->channels.find(frame->head.channel);
  if (it == b->channels.end()) return;
  std::lock_guard<std::mutex> q(it->second->mutex);
  ++it->second->state.error_frames;
  std::snprintf(it->second->state.last_error, sizeof it->second->state.last_error, "error frame from the board");
}

using Callback = void (*)(usb_rx_frame_t*);
const Callback kReceive[kSlots] = {onReceive<0>, onReceive<1>, onReceive<2>, onReceive<3>};
const Callback kError[kSlots] = {onError<0>, onError<1>, onError<2>, onError<3>};

int adapterSend(void* self, const motorlab_can_frame* f) {
  auto* c = static_cast<Channel*>(self);
  uint8_t payload[64] = {0};
  const uint8_t len = f->len > 8 ? 8 : f->len;
  std::memcpy(payload, f->data, len);
  device_channel_send_fast(c->board->dev, c->channel, f->id, 1, f->extended != 0, f->fd != 0, f->brs != 0, len, payload);
  std::lock_guard<std::mutex> q(c->mutex);
  ++c->state.sent;
  return 1;
}

int adapterReceive(void* self, motorlab_can_frame* f, double timeout) {
  auto* c = static_cast<Channel*>(self);
  std::unique_lock<std::mutex> q(c->mutex);
  if (c->queue.empty() && timeout > 0.0) {
    c->arrived.wait_for(q, std::chrono::duration<double>(timeout), [&] { return !c->queue.empty(); });
  }
  if (c->queue.empty()) return 0;
  *f = c->queue.front();
  c->queue.pop_front();
  return 1;
}

const char* adapterName(void* self) { return static_cast<Channel*>(self)->name.c_str(); }

void adapterState(void* self, motorlab_can_state* s) {
  auto* c = static_cast<Channel*>(self);
  std::lock_guard<std::mutex> q(c->mutex);
  *s = c->state;
}

void adapterClose(void* self) {
  auto* c = static_cast<Channel*>(self);
  Board* b = c->board;
  bool last;
  {  // unhook first: the library's thread no longer reaches this channel / board
    std::lock_guard<std::mutex> lock(g_mutex);
    b->channels.erase(c->channel);
    last = b->channels.empty();
    if (last) g_slots[b->slot] = nullptr;
  }
  // the library's own calls outside the lock (its receive thread takes the lock in the callbacks)
  device_close_channel(b->dev, c->channel);
  delete c;
  if (!last) return;
  device_close(b->dev);
  delete b;
  std::lock_guard<std::mutex> lock(g_mutex);
  bool any = false;
  for (Board* s : g_slots) any = any || s;
  if (!any && g_handle) {
    damiao_handle_destroy(g_handle);
    g_handle = nullptr;
  }
}

}  // namespace

extern "C" MOTORLAB_CAN_PLUGIN_EXPORT int motorlab_can_plugin_open(const char* json, motorlab_can_bus_ops* ops,
                                                                  char* error, size_t error_size) {
  const nlohmann::json c = nlohmann::json::parse(json, nullptr, false);
  const auto get = [&](const char* k, auto def) { return c.is_object() ? c.value(k, def) : def; };
  const std::string kind = get("device", std::string("usb2canfd"));
  const device_def_t type = kind == "usb2canfd_dual" ? DEV_USB2CANFD_DUAL : DEV_USB2CANFD;
  const std::string serial = get("serial", std::string());
  const int index = get("index", 0);
  const int channel = get("channel", 0);
  const bool fd = get("fd", true);
  const int bitrate = get("bitrate", 1000000), data_bitrate = get("data_bitrate", 5000000);
  const double sp = get("sample_point", 0.75), dsp = get("data_sample_point", 0.75);

  std::lock_guard<std::mutex> lock(g_mutex);
  if (!g_handle) g_handle = damiao_handle_create(type);
  if (!g_handle) {
    std::snprintf(error, error_size, "the dm_device library did not start");
    return 0;
  }
  // the board: already open (another channel of it), or find it
  device_handle* list[16] = {nullptr};
  int count = 0;
  damiao_handle_find_devices(g_handle);
  damiao_handle_get_devices(g_handle, list, &count);
  device_handle* dev = nullptr;
  std::string found;
  for (int i = 0, n = 0; i < count; ++i) {
    char sn[255] = {0};
    device_get_serial_number(list[i], sn, sizeof sn);
    found += std::string(found.empty() ? "" : ", ") + sn;
    if (serial.empty() ? n++ == index : serial == sn) dev = list[i];
  }
  if (!dev) {
    std::snprintf(error, error_size, "no %s board %s (found: %s)", kind.c_str(),
                  serial.empty() ? ("#" + std::to_string(index)).c_str() : serial.c_str(), found.empty() ? "none" : found.c_str());
    return 0;
  }
  Board* board = nullptr;
  for (Board* b : g_slots) {
    if (b && b->dev == dev) board = b;
  }
  if (!board) {
    int slot = -1;
    for (int s = 0; s < kSlots && slot < 0; ++s) {
      if (!g_slots[s]) slot = s;
    }
    if (slot < 0) {
      std::snprintf(error, error_size, "at most %d boards at once", kSlots);
      return 0;
    }
    if (!device_open(dev)) {
      std::snprintf(error, error_size, "the board did not open (in use? udev rule for 34b7:6877?)");
      return 0;
    }
    board = new Board{dev, slot, {}};
    g_slots[slot] = board;
    device_hook_to_rec(dev, kReceive[slot]);
    device_hook_to_err(dev, kError[slot]);
  }
  if (board->channels.count(uint8_t(channel))) {
    std::snprintf(error, error_size, "channel %d is already open", channel);
    return 0;
  }
  if (!device_channel_set_baud_with_sp(dev, uint8_t(channel), fd, bitrate, data_bitrate, float(sp), float(dsp)) ||
      !device_open_channel(dev, uint8_t(channel))) {
    std::snprintf(error, error_size, "channel %d did not open at %d bit/s", channel, bitrate);
    if (board->channels.empty()) {
      device_close(dev);
      g_slots[board->slot] = nullptr;
      delete board;
    }
    return 0;
  }
  auto* ch = new Channel;
  ch->board = board;
  ch->channel = uint8_t(channel);
  ch->fd = fd;
  char sn[255] = {0};
  device_get_serial_number(dev, sn, sizeof sn);
  ch->name = "dm_u2canfd " + std::string(sn) + " ch" + std::to_string(channel) + " (Damiao dm_device library)";
  ch->state.health = 0;
  board->channels[uint8_t(channel)] = ch;
  ops->abi = MOTORLAB_CAN_PLUGIN_ABI;
  ops->self = ch;
  ops->send = adapterSend;
  ops->receive = adapterReceive;
  ops->name = adapterName;
  ops->state = adapterState;
  ops->close = adapterClose;
  return 1;
}
