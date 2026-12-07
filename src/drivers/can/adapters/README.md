# CAN adapters: every bus is one

motorlab's core has no built-in bus. Every way of reaching a CAN bus is an **adapter**: a small
shared library that maps motorlab's CAN interface (send a frame, receive a frame) onto the
interface's own API. That covers the kernel's SocketCAN, a vendor SDK used as shipped, and the
simulation. The config chooses the adapter, so switching boards, or switching between hardware and
simulation, only changes the `"bus"` line:

```json
{"bus": "socketcan", "interface": "can0"}                       // Jetson Orin NX (kernel)
{"bus": "dm_u2can",  "port": "/dev/ttyACM0"}                    // Damiao USB2CAN, u2can SDK
{"bus": "dm_u2canfd", "channel": 0, "bitrate": 1000000}         // Damiao USB2CANFD, libdm_device
{"bus": "shm", "name": "robot_sim"}                             // the simulation in another process
{"bus": "sim"}                                                   // the simulation in this process
{"bus": "plugin", "library": "/opt/acme/libacme_motorlab.so"}   // any adapter, by path
```

`"bus": "<name>"` loads `motorlab_can_<name>.so` (Windows: `.dll`). motorlab looks for it in these
folders, in order:
1. `$MOTORLAB_CAN_PLUGIN_PATH`;
2. the program's own folder;
3. the build's `bin/`.

Everything above the bus stays the same: the devices (Damiao, CiA 402, CiA 406), `CanSystem`, the
Python `RealDriver`.

| adapter | interface | API / SDK used as shipped | config keys |
|---|---|---|---|
| `socketcan` | Jetson Orin NX `can0`, kernel USB-CAN adapters (Linux) | the kernel's SocketCAN | `interface` |
| `dm_u2can` | Damiao USB2CAN (serial) | `u2can/include`: `SerialPort.h`, `damiao.h` frame structs | `port`, `baud` |
| `dm_u2canfd` | Damiao USB2CANFD, -DUAL | `u2canfd/lib/<platform>/libdm_device` + `pub_user.h` | `device` (`usb2canfd` / `usb2canfd_dual`), `serial`, `index`, `channel`, `bitrate`, `data_bitrate`, `fd`, `sample_point`, `data_sample_point` |
| `dm_usb2can` | Damiao USB2CAN (serial) | none: motorlab's own code for its serial framing | `port`, `baud` |
| `shm` | a CAN bus in shared memory: the simulation in another process | [shm_can_ring.h](shm_can_ring.h) | `name`, `wait`, `create`, `capacity` |
| `sim` | simulated devices in this process | motorlab_sim | `time_scale`, `drop`, `seed` |

## The simulation as a bus

`motorlab_can_sim_server CONFIG.json` runs the simulated devices in their own process. It hosts
Damiao motors, CiA 402 drives, CiA 406 encoders and CANopen nodes on the C++ actuator model, on a
CAN bus in shared memory (`/dev/shm/<name>`). The robot program opens **the same config** with
`"bus": {"bus": "shm", "name": ...}` and can't tell it from hardware: the same frames and timing
behaviour, and the program even sees the simulator stop (stale replies, bus closed). From Python:
`with SimServer(cfg): ...` (`motorlab.driver`).

The shared memory is a broadcast ring, like a wire. Every participant sees every frame from the
others, in order, and several programs can attach at once. The layout is plain (header, then slots
of `motorlab_can_frame`; see [shm_can_ring.h](shm_can_ring.h)), so a simulator in another language
can join too, for example a Python / MuJoCo device simulator. `"sim"` is the same set of devices in
the program's own process.

CMake always builds `sim`. It builds `socketcan` on Linux, and `dm_usb2can`, `shm` and the
simulator server on Linux and macOS. It builds a vendor-SDK adapter only when that SDK is found:
- `MOTORLAB_DAMIAO_SDK_INCLUDE` for u2can;
- `MOTORLAB_DM_U2CANFD_SDK` for u2canfd. On Linux this one also needs libusb-1.0, because
  `libdm_device` leaves libusb for the program to link. The u2canfd SDK ships builds for x86_64,
  aarch64 (Jetson), MSVC and MinGW; CMake picks the one for the build.

Worked examples (a frame tool, a device control loop, an adapter written from scratch, configs for
every bus): [../../../examples/can/README.md](../../../examples/can/README.md).

## Writing an adapter for another board

You only need [../can_bus_plugin.h](../can_bus_plugin.h), which is plain C, plus the board's SDK.
The adapter exports one function. That function opens the board from the JSON config and fills a
table of five functions. Use [dm_u2canfd_adapter.cpp](dm_u2canfd_adapter.cpp) as the model for an
SDK that delivers frames through a callback, and [dm_u2can_adapter.cpp](dm_u2can_adapter.cpp) for
one you poll.

```c
#include "can_bus_plugin.h"
#include "acme_can.h"                       /* the vendor SDK, unchanged */

static int  acme_send(void* self, const motorlab_can_frame* f)  { return acme_tx(self, f->id, f->data, f->len) == ACME_OK; }
static int  acme_recv(void* self, motorlab_can_frame* f, double t) { /* wait up to t s; fill f; 1 if a frame */ }
static const char* acme_name(void* self) { return "acme usb2can"; }
static void acme_close(void* self) { acme_close_device(self); }

MOTORLAB_CAN_PLUGIN_EXPORT int motorlab_can_plugin_open(const char* json, motorlab_can_bus_ops* ops,
                                                      char* error, size_t error_size) {
  void* dev = acme_open_device(/* settings from json */);
  if (!dev) { snprintf(error, error_size, "no acme board"); return 0; }
  ops->abi = MOTORLAB_CAN_PLUGIN_ABI; ops->self = dev;
  ops->send = acme_send; ops->receive = acme_recv; ops->name = acme_name; ops->state = NULL; ops->close = acme_close;
  return 1;
}
```

**Building it:** inside this project, add one line to `motorlab/CMakeLists.txt`:

```cmake
motorlab_can_adapter(acme drivers/can/adapters/acme_adapter.cpp)
```

Then link the SDK. Outside this project, build any shared library named
`motorlab_can_acme.so` / `motorlab_can_acme.dll`. Either way, select it with `{"bus": "acme", ...}`.

If the adapter is C++ and already has a `motorlab::CanBus` class, use
[export_can_bus.h](export_can_bus.h). `MOTORLAB_CAN_EXPORT_BUS(openAcme)` exports it, as
`socketcan`, `dm_usb2can` and `sim` do. `cmake --install` puts the adapters next to the programs,
where they are found.

**Rules:**
- `receive()` returns within `timeout` seconds.
- The host calls one function at a time.
- If the SDK delivers frames on its own thread, queue them and hand them out in `receive()`.
- Never call `exit()` on an error; return 0 with a reason in `error`. Some vendor wrappers do exit,
  so call the SDK's lower-level API instead, as both Damiao adapters do.
