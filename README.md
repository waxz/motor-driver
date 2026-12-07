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
- Network access during configuration to download Eigen, nlohmann/json and pybind11
- For the Python bindings: a Python 3.8+ with its headers (a venv made by uv or
  `python3 -m venv` from a Python with `python3-dev` installed)
- For the presets: Ninja (`sudo apt install ninja-build`, or `pip install ninja`)

The configured build currently supports Linux; the serial example uses Linux
serial-port APIs.

## Build

From the repository root:

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel
```

The `test_damiao` example is built at `build/bin/test_damiao`.

With CMake 3.25+ and Ninja, the presets configure, build, test and package in one go:

```sh
cmake --workflow --preset linux-release   # or linux-debug (ASan/UBSan)
```

## Python bindings

The build also makes the Python package `motorlab` (pybind11) in `<build>/python`, for the
Python that is active when you configure: activate a venv first, or pass
`-DPython_EXECUTABLE=/path/to/python`. Without a Python that has headers the bindings are skipped
with a warning; `-DMOTORLAB_PYTHON=OFF` turns them off.

```sh
source ~/my-venv/bin/activate
cmake --workflow --preset linux-release
export PYTHONPATH=$PWD/out/build/linux-release/python
```

```python
import motorlab as ml

drv = ml.open_driver({"driver": "damiao", "port": "/dev/ttyACM0", "baud": 921600,
                      "motors": [{"name": "joint1", "type": "DM4310", "id": 1, "master": 0x11}]})
guard = ml.SafetyGuard(ml.SafetyLimits(position_min=-1, position_max=1, max_velocity=3, max_torque=2))
with drv:                                     # every motor is disabled on exit
    drv.enable(0)
    f = drv.read(0)
    for _ in range(1000):
        c = guard.apply(ml.Command(mode=ml.Mode.Impedance, position=0.3, kp=20, kd=0.5), f, drv.now())
        if guard.hard_stop():
            break
        f = drv.send(0, c)                    # the GIL is released while the driver talks to the bus
        drv.wait(0.002)
```

What is bound, with the C++ names in snake_case:
- the actuator API: `open_driver`, `open_driver_file`, `ActuatorDriver` (subclass it to write a
  driver in Python), `DamiaoDriver`, `Command`, `Feedback`, `Mode`, `Bench`;
- `SafetyGuard` and `SafetyLimits`;
- `Lifecycle`, `LifecycleSteps` (subclass it; a step returns `True`, `False` or `(ok, why)`),
  `Health`;
- `SensorDriver` and `SensorReading`;
- the algorithms: `estimate_derivatives`, `TrackingObserver`, `KinematicTracker`,
  `OnlineDynamicsEstimator`, `ExcitationProfile`, `minimum_jerk`, `cubic_interpolate`,
  `BamTrajectory`;
- `motorlab.damiao`: the Damiao protocol facts (motor types, limits, modes, registers).

Structs take their fields as keyword arguments (`ml.Command(mode=ml.Mode.Torque, torque=0.1)`). A
driver that cannot be opened raises `RuntimeError` with the driver's reason. CANopen and the CAN
stack are not bound yet.

The tests (`python/tests`, run by `ctest`) drive the real `DamiaoDriver` and the DM SDK's serial
code against a fake USB2CAN adapter on a pseudo-terminal (`python/tests/fake_damiao.py`), so they
need no hardware.

## Run the Damiao example

The example in `src/test_damiao.cpp` communicates with real hardware. It opens
`/dev/m1` at 921600 baud and sends motor-control commands. Connect compatible
hardware and verify the serial device and motor settings in the source before
running:

```sh
./build/bin/test_damiao
```

Press Ctrl+C to stop the control loop.
