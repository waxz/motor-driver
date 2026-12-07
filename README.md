# Motor Driver

This repository contains Damiao motor-control helpers and a vendor-neutral motor
driver stack built around a shared actuator API.

## Components

- `include/SerialPort.h` and `include/damiao.h` provide the Damiao USB-to-CAN
  serial helper and motor-control API.
- `src/core/` contains shared actuator types, safety, and lifecycle handling.
- `src/algorithms/` contains estimation, online identification, and trajectory
  algorithms.
- `src/drivers/` contains CAN, CANopen, and Damiao drivers and bus adapters.
  See the [driver overview](src/drivers/README.md) and
  [CAN adapter guide](src/drivers/can/adapters/README.md) for details.

## Requirements

- Linux
- CMake 3.21 or newer
- A C++17 compiler
- Network access during configuration to download Eigen and nlohmann/json

The configured build currently supports Linux; the serial example uses Linux
serial-port APIs.

## Build

From the repository root:

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel
```

The `test_damiao` example is built at `build/bin/test_damiao`.

## Run the Damiao example

The example in `src/test_damiao.cpp` communicates with real hardware. It opens
`/dev/m1` at 921600 baud and sends motor-control commands. Connect compatible
hardware and verify the serial device and motor settings in the source before
running:

```sh
./build/bin/test_damiao
```

Press Ctrl+C to stop the control loop.
