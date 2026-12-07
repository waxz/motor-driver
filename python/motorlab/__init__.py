"""motorlab: one actuator API for real and simulated motors (Python bindings of the C++ library).

    import motorlab as ml
    drv = ml.open_driver({"driver": "damiao", "port": "/dev/ttyACM0", "baud": 921600,
                          "motors": [{"name": "joint1", "type": "DM4310", "id": 1, "master": 0x11}]})
    guard = ml.SafetyGuard(ml.SafetyLimits(position_min=-1, position_max=1, max_velocity=3, max_torque=2))
    with drv:                                    # every motor is disabled on exit
        drv.enable(0)
        f = drv.read(0)
        while running:
            c = ml.Command(mode=ml.Mode.Impedance, position=target, kp=20, kd=0.5)
            c = guard.apply(c, f, drv.now())
            if guard.hard_stop():
                drv.disable(0); break
            f = drv.send(0, c)
            drv.wait(0.002)

Bound: the actuator API and its types, SafetyGuard, Lifecycle, the sensor API, the algorithms
(estimation, online identification, trajectories), the Damiao protocol facts (motorlab.damiao) and
the Damiao serial driver. Not yet: CANopen and the CAN stack.
"""

from ._motorlab import *  # noqa: F401,F403
from ._motorlab import damiao  # noqa: F401
