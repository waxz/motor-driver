"""Drive every motor in a config file: connect the USB2CAN adapter, check and enable each motor,
switch it to impedance (MIT) mode holding where it is, then send commands and print the feedback.

    export PYTHONPATH=<build>/python              # e.g. out/build/linux-release/python
    python examples/arm6_demo.py examples/damiao_arm6.json            # hold each joint for 3 s
    python examples/arm6_demo.py examples/damiao_arm6.json --move     # each joint out by 0.1 rad and back

Every motor is disabled when the program ends, also on Ctrl+C or an error. Each command goes
through a SafetyGuard around the joint's start position; a hard stop disables everything.
"""

from __future__ import annotations

import argparse
import sys

import motorlab as ml


def main() -> int:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("config", help="driver config (JSON), e.g. examples/damiao_arm6.json")
    p.add_argument("--move", action="store_true", help="move each joint out by --amplitude and back (default: hold)")
    p.add_argument("--amplitude", type=float, default=0.1, help="rad (default 0.1)")
    p.add_argument("--kp", type=float, default=10.0, help="N m/rad (default 10)")
    p.add_argument("--kd", type=float, default=0.5, help="N m s/rad (default 0.5)")
    p.add_argument("--dt", type=float, default=0.004, help="s per tick (default 0.004: 6 motors on one adapter)")
    p.add_argument("--max-torque", type=float, default=3.0, help="N m, the guard's limit (default 3)")
    a = p.parse_args()

    # 1. Connect: opens the USB2CAN adapter's serial port and registers each motor
    drv = ml.open_driver_file(a.config)
    n = drv.size()
    print(f"connected: {n} motors: " + ", ".join(f"{drv.name(i)} ({drv.model(i)})" for i in range(n)))

    with drv:  # disables every motor on the way out
        # 2. Enable each motor and check it answers: an enabled motor reports state 1
        q0 = []
        for i in range(n):
            drv.enable(i)
            f = drv.read(i)
            if not f.enabled:
                print(f"{drv.name(i)} does not answer as enabled (state {f.error}): check its id, master id and "
                      f"power. Stopping.", file=sys.stderr)
                return 1
            q0.append(f.position)
            print(f"  {drv.name(i)} enabled at {f.position:+.3f} rad")

        # 3. Configure: the first impedance command switches each motor to MIT mode (a register
        #    write and read-back, ~0.2 s each); hold the start position
        guards, last = [], []
        for i in range(n):
            f = drv.send(i, ml.Command(mode=ml.Mode.Impedance, position=q0[i], kp=a.kp, kd=a.kd))
            if f.rejected:
                print(f"{drv.name(i)} did not switch to MIT mode. Stopping.", file=sys.stderr)
                return 1
            room = a.amplitude + 0.2
            guards.append(ml.SafetyGuard(ml.SafetyLimits(
                position_min=q0[i] - room, position_max=q0[i] + room, margin=0.05, overshoot=0.05,
                max_velocity=2.0, max_torque=a.max_torque)))
            last.append(f)
        print(f"all in MIT mode, kp {a.kp:g}, kd {a.kd:g}")

        # 4. Command and feedback: out and back on a minimum-jerk path (or hold), every dt
        ramp, hold = 1.5, 0.5
        duration = 2 * ramp + hold if a.move else 3.0
        t0 = drv.now()
        next_print = 0.0
        while (t := drv.now() - t0) < duration:
            if not a.move:
                offset = 0.0
            elif t < ramp:
                offset = ml.minimum_jerk(0.0, a.amplitude, ramp, t).value
            elif t < ramp + hold:
                offset = a.amplitude
            else:
                offset = ml.minimum_jerk(a.amplitude, 0.0, ramp, t - ramp - hold).value
            for i in range(n):
                cmd = ml.Command(mode=ml.Mode.Impedance, position=q0[i] + offset, kp=a.kp, kd=a.kd)
                safe = guards[i].apply(cmd, last[i], drv.now())
                if guards[i].hard_stop():
                    print(f"{drv.name(i)}: hard stop ({guards[i].reason()}): disabling all", file=sys.stderr)
                    return 1
                last[i] = drv.send(i, safe)
            if t >= next_print:
                next_print += 0.25
                print(f"t={t:4.2f} s  target offset {offset:+.3f} rad")
                for i in range(n):
                    f = last[i]
                    print(f"  {drv.name(i):>4}  offset {f.position - q0[i]:+.3f} rad  {f.velocity:+6.2f} rad/s  "
                          f"{f.torque:+6.2f} N m" + ("" if guards[i].ok() else f"  [{guards[i].reason()}]"))
            drv.wait(a.dt)
    print("done: all motors disabled")
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except KeyboardInterrupt:  # the with-block has already disabled every motor
        print("\ninterrupted: all motors disabled")
        sys.exit(130)
