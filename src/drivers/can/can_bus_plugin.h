/* CAN bus adapter plugins: the mapping from motorlab's unified CanBus API to a vendor's own SDK.
 *
 * Every USB2CAN board ships its own SDK (a serial protocol, a closed .so / .dll with its own API).
 * motorlab keeps each SDK as it is: an adapter is a small shared library, built against that SDK,
 * that exports ONE C function filling a table of 5 functions (send, receive, name, state, close).
 * The config picks the adapter, so changing the board changes one line, no rebuild of motorlab:
 *
 *   {"bus": "dm_u2canfd", "channel": 0, "bitrate": 1000000}     -> motorlab_can_dm_u2canfd.so / .dll
 *   {"bus": "plugin", "library": "/opt/acme/libacme_motorlab.so", ...}   (any path)
 *
 * Search for "bus": "<name>" when <name> is not built in (socketcan, dm_usb2can, sim):
 *   1. "library" in the config;  2. $MOTORLAB_CAN_PLUGIN_PATH (':' / ';' separated folders);
 *   3. the folder of the running program;  4. the build's plugin folder (MOTORLAB_CAN_PLUGIN_DIR)
 * for libmotorlab_can_<name>.so | motorlab_can_<name>.so | motorlab_can_<name>.dll.
 *
 * Writing an adapter (C or C++, any compiler; only this header from motorlab):
 *
 *   #include "can_bus_plugin.h"
 *   static int my_send(void* self, const motorlab_can_frame* f) { ... vendor_send(...); return 1; }
 *   static int my_receive(void* self, motorlab_can_frame* f, double timeout) { ... return got; }
 *   static const char* my_name(void* self) { return "acme usb2can"; }
 *   static void my_close(void* self) { ... vendor_close(...); }
 *   MOTORLAB_CAN_PLUGIN_EXPORT int motorlab_can_plugin_open(const char* json, motorlab_can_bus_ops* ops,
 *                                                         char* error, size_t error_size) {
 *     ... parse json (the bus config as text), open the device ...
 *     ops->abi = MOTORLAB_CAN_PLUGIN_ABI; ops->self = device;
 *     ops->send = my_send; ops->receive = my_receive; ops->name = my_name; ops->state = NULL; ops->close = my_close;
 *     return 1;   // 0: failed, reason in `error`
 *   }
 *
 * receive() must return within `timeout` seconds (0: do not wait). Frames are classic CAN (len <= 8)
 * today; `fd` and the 64-byte payload are there for CAN FD adapters. Threads: the host calls one
 * function at a time; an SDK that delivers frames on its own thread (a callback) queues them for
 * receive(). See drivers/can/adapters/ for the Damiao adapters (u2can serial SDK, u2canfd library).
 */

#ifndef MOTORLAB_DRIVERS_CAN_CAN_BUS_PLUGIN_H
#define MOTORLAB_DRIVERS_CAN_CAN_BUS_PLUGIN_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define MOTORLAB_CAN_PLUGIN_ABI 1

#if defined(_WIN32)
#define MOTORLAB_CAN_PLUGIN_EXPORT __declspec(dllexport)
#else
#define MOTORLAB_CAN_PLUGIN_EXPORT __attribute__((visibility("default")))
#endif

typedef struct motorlab_can_frame {
  uint32_t id;       /* 11-bit, or 29-bit when extended */
  uint8_t len;       /* data bytes: 0..8 (CAN FD: up to 64) */
  uint8_t extended;  /* 1: 29-bit id */
  uint8_t fd;        /* 1: CAN FD frame */
  uint8_t brs;       /* CAN FD: bit rate switch */
  uint8_t data[64];
  double time;       /* s, when it was received (any monotonic clock; the host restamps) */
} motorlab_can_frame;

typedef struct motorlab_can_state {
  int health;        /* 0 unknown, 1 error-active, 2 warning, 3 passive, 4 bus-off */
  uint64_t sent, received, send_failures, error_frames;
  char last_error[160];
} motorlab_can_state;

typedef struct motorlab_can_bus_ops {
  uint32_t abi;  /* MOTORLAB_CAN_PLUGIN_ABI */
  void* self;    /* the adapter's own state, passed back to every call */
  int (*send)(void* self, const motorlab_can_frame* frame);                  /* 1 sent, 0 failed */
  int (*receive)(void* self, motorlab_can_frame* frame, double timeout_s);   /* 1 a frame, 0 none */
  const char* (*name)(void* self);
  void (*state)(void* self, motorlab_can_state* state);                      /* may be NULL */
  void (*close)(void* self);
} motorlab_can_bus_ops;

/* The one exported function: opens the bus from its JSON config (the "bus" object as text) */
typedef int (*motorlab_can_plugin_open_fn)(const char* json_config, motorlab_can_bus_ops* ops, char* error,
                                           size_t error_size);
#define MOTORLAB_CAN_PLUGIN_SYMBOL "motorlab_can_plugin_open"

#ifdef __cplusplus
}
#endif

#endif /* MOTORLAB_DRIVERS_CAN_CAN_BUS_PLUGIN_H */
