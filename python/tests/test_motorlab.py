"""Tests of the Python bindings (unittest, no other dependency). Run by ctest, or:

    PYTHONPATH=<build>/python python -m unittest discover -s python/tests
"""

import math
import os
import sys
import threading
import time
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import motorlab as ml  # noqa: E402
from fake_damiao import FakeDamiao  # noqa: E402


class Types(unittest.TestCase):
    def test_command_kwargs_and_defaults(self):
        c = ml.Command(mode=ml.Mode.Impedance, position=0.3, kp=20.0, kd=0.5)
        self.assertEqual(c.mode, ml.Mode.Impedance)
        self.assertEqual((c.position, c.velocity, c.kp, c.kd), (0.3, 0.0, 20.0, 0.5))
        self.assertTrue(math.isinf(c.torque_limit))
        self.assertIn("Mode.Impedance", repr(c))
        self.assertEqual(ml.Command().mode, ml.Mode.Torque)

    def test_unknown_field_raises(self):
        with self.assertRaises(AttributeError):
            ml.Command(postion=1.0)

    def test_mode_names(self):
        self.assertEqual(ml.mode_name(ml.Mode.PositionProfile), "position_profile")
        self.assertEqual(ml.mode_from_name("impedance"), ml.Mode.Impedance)
        self.assertIsNone(ml.mode_from_name("nope"))

    def test_feedback(self):
        f = ml.Feedback(position=1.0, enabled=True)
        self.assertTrue(f.enabled)
        self.assertTrue(math.isnan(f.temperature_mos))

    def test_bench(self):
        b = ml.Bench.pendulum(0.5, 0.2)
        self.assertAlmostEqual(b.inertia(), 0.5 * 0.2 ** 2)
        self.assertAlmostEqual(b.gravity_torque(), 0.5 * 9.81 * 0.2, places=2)


class Safety(unittest.TestCase):
    def limits(self):
        return ml.SafetyLimits(position_min=-1.0, position_max=1.0, max_velocity=2.0, max_torque=1.0)

    def test_clamps_target_into_range(self):
        g = ml.SafetyGuard(self.limits())
        safe = g.apply(ml.Command(mode=ml.Mode.PositionDirect, position=5.0), ml.Feedback(), 0.0)
        self.assertTrue(g.ok())
        self.assertLessEqual(safe.position, 1.0)

    def test_hard_stop_on_nan(self):
        g = ml.SafetyGuard(self.limits())
        g.apply(ml.Command(mode=ml.Mode.Torque, torque=0.1), ml.Feedback(position=float("nan")), 0.0)
        self.assertTrue(g.hard_stop())
        self.assertEqual(g.state(), ml.SafetyState.HardStop)
        self.assertTrue(g.reason())

    def test_soft_stop_on_overspeed(self):
        g = ml.SafetyGuard(self.limits())
        g.apply(ml.Command(mode=ml.Mode.Velocity, velocity=1.0), ml.Feedback(velocity=3.5), 0.0)
        self.assertEqual(g.state(), ml.SafetyState.SoftStop)


class Steps(ml.LifecycleSteps):
    def __init__(self):
        super().__init__()
        self.fault = False
        self.on = False

    def probe(self):
        return True

    def configure(self):
        return True

    def start(self):
        self.on = True
        return True

    def stop(self):
        self.on = False

    def clear_fault(self):
        self.fault = False
        return True, "cleared"

    def health(self):
        return ml.Health(fault=self.fault, output_on=self.on)


class Lifecycle(unittest.TestCase):
    def test_flow_with_python_steps(self):
        steps = Steps()
        life = ml.Lifecycle(steps, "knee")
        seen = []
        life.on_transition(lambda t: seen.append((t.from_state, t.to_state)))
        self.assertEqual(life.state(), ml.LifecycleState.Offline)
        self.assertTrue(life.connect())
        self.assertEqual(life.state(), ml.LifecycleState.Standby)
        self.assertTrue(life.start())
        self.assertTrue(life.operational() and steps.on)
        steps.fault = True
        life.observe(steps.health())
        self.assertEqual(life.state(), ml.LifecycleState.Fault)
        self.assertTrue(life.reset())
        self.assertEqual(life.state(), ml.LifecycleState.Standby)
        life.close()
        self.assertEqual(life.state(), ml.LifecycleState.Offline)
        self.assertIn((ml.LifecycleState.Standby, ml.LifecycleState.Starting), seen)
        self.assertGreaterEqual(len(life.history()), 6)

    def test_failing_step_reason(self):
        class Bad(Steps):
            def probe(self):
                return False, "no reply"

        life = ml.Lifecycle(Bad(), "x")
        self.assertFalse(life.connect())
        self.assertIn("no reply", life.reason())


class Algorithms(unittest.TestCase):
    def test_estimate_derivatives(self):
        t = [i * 0.002 for i in range(1000)]
        q = [math.sin(2 * x) for x in t]
        d = ml.estimate_derivatives(t, q, 0.02)
        self.assertAlmostEqual(d.velocity[500], 2 * math.cos(2 * t[500]), places=3)
        self.assertAlmostEqual(d.acceleration[500], -4 * math.sin(2 * t[500]), places=1)

    def test_trackers(self):
        obs, kin = ml.TrackingObserver(30.0), ml.KinematicTracker(30.0)
        obs.reset(0.0)
        kin.reset(0.0)
        for i in range(2000):
            q = 0.5 * i * 0.001  # 0.5 rad/s ramp
            obs.update(q, 0.001)
            kin.update(q, 0.001)
        self.assertAlmostEqual(obs.velocity(), 0.5, places=3)
        self.assertAlmostEqual(kin.velocity(), 0.5, places=3)

    def test_online_identification(self):
        J, coulomb, viscous = 0.02, 0.1, 0.05
        est = ml.OnlineDynamicsEstimator(ml.OnlineDynamicsEstimator.Options(gravity=False, bias=False))
        dt = 0.001
        for i in range(40000):
            t = i * dt
            v = math.sin(3 * t) + 0.5 * math.sin(7.3 * t)
            a = 3 * math.cos(3 * t) + 3.65 * math.cos(7.3 * t)
            tau = J * a + coulomb * math.tanh(v / 0.01) + viscous * v
            est.update_with_acceleration(0.0, v, a, tau)
        e = est.estimate()
        self.assertAlmostEqual(e.inertia, J, places=3)
        self.assertAlmostEqual(e.coulomb, coulomb, places=2)
        self.assertAlmostEqual(e.viscous, viscous, places=2)
        self.assertGreater(e.samples, 1000)

    def test_profiles(self):
        p = ml.ExcitationProfile(ml.ProfileSpec(shape=ml.ProfileShape.Chirp, duration=10.0))
        self.assertEqual(p.at(0.0).value, 0.0)
        self.assertLessEqual(max(abs(p.at(i * 0.01).value) for i in range(1000)), 1.0 + 1e-9)
        mj = ml.minimum_jerk(0.0, 1.0, 2.0, 1.0)
        self.assertAlmostEqual(mj.value, 0.5)
        self.assertAlmostEqual(ml.cubic_interpolate([ml.Keyframe(0, 0), ml.Keyframe(1, 2)], 0.5).value, 1.0)
        b = ml.BamTrajectory(ml.BamShape.Steps)
        self.assertEqual(b.duration(), 6.0)
        lo, hi, speed = b.bounds()
        self.assertLessEqual(lo, hi)
        self.assertIn(ml.BamShape.LiftAndDrop, ml.bam_shapes())


class DamiaoProtocol(unittest.TestCase):
    def test_facts(self):
        dm = ml.damiao
        self.assertEqual(dm.limit_param(dm.MotorType.DM4310).TAU_MAX, 10.0)
        self.assertEqual(dm.motor_type_from_name("DM8009"), dm.MotorType.DM8009)
        self.assertEqual(dm.dm_mode(ml.Command(mode=ml.Mode.Impedance)), dm.ControlMode.MIT)
        self.assertEqual(dm.dm_mode(ml.Command(mode=ml.Mode.Torque)), dm.ControlMode.MIT)
        self.assertEqual(dm.generic_mode(dm.ControlMode.VEL), ml.Mode.Velocity)


class PyDriver(ml.ActuatorDriver):
    """A driver written in Python: one ideal motor that goes where it is told."""

    def __init__(self):
        super().__init__()
        self.q, self.on, self.t = 0.0, False, 0.0

    def size(self): return 1
    def name(self, motor): return "sim"
    def model(self, motor): return "ideal"
    def enable(self, motor): self.on = True; return True
    def disable(self, motor): self.on = False
    def send(self, motor, command):
        if self.on:
            self.q = command.position
        return self.read(motor)
    def read(self, motor): return ml.Feedback(position=self.q, enabled=self.on)
    def now(self): return self.t
    def wait(self, dt): self.t += dt


class Drivers(unittest.TestCase):
    def test_registry(self):
        self.assertIn("damiao", ml.registered_drivers())

    def test_unknown_driver_raises_with_reason(self):
        with self.assertRaisesRegex(RuntimeError, "no driver"):
            ml.open_driver({"driver": "nope"})

    def test_missing_port_raises_with_reason(self):
        cfg = {"driver": "damiao", "port": "/dev/does-not-exist", "motors": [{"type": "DM4310", "id": 1}]}
        with self.assertRaisesRegex(RuntimeError, "cannot open /dev/does-not-exist"):
            ml.open_driver(cfg)

    def test_python_subclass(self):
        d = PyDriver()
        with d:
            d.enable(0)
            f = d.send(0, ml.Command(mode=ml.Mode.PositionDirect, position=0.4))
            self.assertEqual(f.position, 0.4)
            d.wait(0.01)
            self.assertAlmostEqual(d.now(), 0.01)
        self.assertFalse(d.on)  # __exit__ disabled it
        self.assertEqual(d.names(), ["sim"])
        g = ml.SafetyGuard(ml.SafetyLimits(position_min=-0.2, position_max=0.2))
        self.assertLessEqual(g.apply(ml.Command(mode=ml.Mode.PositionDirect, position=0.4), ml.Feedback(), 0.0).position, 0.2)


@unittest.skipUnless(sys.platform.startswith("linux"), "pseudo-terminals")
class DamiaoOnFakeAdapter(unittest.TestCase):
    """The real DamiaoDriver and DM SDK serial code, talking to a fake adapter on a pty."""

    def config(self, port):
        return {"driver": "damiao", "port": port, "baud": 921600,
                "motors": [{"name": "joint1", "type": "DM4310", "id": 1, "master": 0x11}]}

    def test_impedance_loop(self):
        with FakeDamiao({1: ("DM4310", 0x11)}) as fake:
            drv = ml.open_driver(self.config(fake.port))
            self.assertIsInstance(drv, ml.DamiaoDriver)
            self.assertEqual((len(drv), drv.name(0), drv.model(0)), (1, "joint1", "DM4310"))
            with drv:
                self.assertTrue(drv.enable(0))
                self.assertTrue(drv.read(0).enabled)
                c = ml.Command(mode=ml.Mode.Impedance, position=0.5, kp=5.0, kd=0.3)
                for _ in range(400):
                    f = drv.send(0, c)
                    drv.wait(0.002)
                self.assertFalse(f.rejected)
                self.assertAlmostEqual(f.position, 0.5, delta=0.02)
                self.assertTrue(f.enabled)
            self.assertFalse(fake.motors[1].enabled)  # __exit__ disabled the motor
            self.assertAlmostEqual(fake.motors[1].cmd[0], 0.0)
            del drv

    def test_late_replies_are_not_missed(self):
        """Replies that take 1 ms (inside the SDK's 2 ms read timeout) must be read by the call that
        asked for them, on every call, not only on the first ones."""
        with FakeDamiao({1: ("DM4310", 0x11)}, reply_delay=0.001) as fake:
            drv = ml.open_driver(self.config(fake.port))
            motor = fake.motors[1]  # disabled, at rest: it stays where it is put
            missed = 0
            for i in range(50):
                motor.q = 0.01 * i
                if abs(drv.read(0).position - motor.q) > 1e-3:
                    missed += 1
            self.assertEqual(missed, 0, f"{missed} of 50 reads returned the previous reply")
            del drv

    def test_send_releases_the_gil(self):
        with FakeDamiao({1: ("DM4310", 0x11)}) as fake:
            drv = ml.open_driver(self.config(fake.port))
            ticks = []
            stop = threading.Event()

            def other():
                while not stop.is_set():
                    ticks.append(time.perf_counter())
                    time.sleep(0.0005)

            th = threading.Thread(target=other)
            th.start()
            drv.enable(0)  # sleeps 100 ms inside the SDK
            stop.set()
            th.join()
            drv.disable(0)
            self.assertGreater(len(ticks), 20)
            del drv


if __name__ == "__main__":
    unittest.main()
