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

## Drive a whole arm from a config file

[examples/damiao_arm6.json](examples/damiao_arm6.json) describes six DM4310 (J1 to J6, ids 1-6,
master ids 17-22) on one USB2CAN adapter at `/dev/m1`. The example program, in C++
([examples/arm6_demo.cpp](examples/arm6_demo.cpp), built as `bin/arm6_demo`) and in Python
([examples/arm6_demo.py](examples/arm6_demo.py)), goes through every motor in such a file:

1. **Connect:** `openDriverFile` / `open_driver_file` opens the adapter's serial port and
   registers each motor.
2. **Enable and check:** each motor is enabled and must report itself enabled, or the program
   stops (check the motor's id, master id and power).
3. **Configure:** the first impedance command switches each motor to MIT mode, holding its start
   position. Each joint gets a SafetyGuard around that position.
4. **Command and feedback:** every 4 ms, each joint gets its target through its guard, and the
   position, speed and torque that come back are printed 4 times a second.

```sh
./out/build/linux-release/bin/arm6_demo examples/damiao_arm6.json          # hold each joint 3 s
./out/build/linux-release/bin/arm6_demo examples/damiao_arm6.json --move   # out by 0.1 rad and back
python examples/arm6_demo.py examples/damiao_arm6.json --move              # the same in Python
```

Every motor is disabled at the end, also on Ctrl+C or a failed check. The Python version also
takes `--amplitude`, `--kp`, `--kd`, `--dt` and `--max-torque`.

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
