"""A fake Damiao USB2CAN adapter with motors behind it, on a pseudo-terminal: the real DamiaoDriver
(and the DM SDK's serial code) talks to it as to the hardware. For tests only.

    with FakeDamiao({1: ("DM4310", 0x11)}) as fake:
        drv = motorlab.open_driver({"driver": "damiao", "port": fake.port, "motors": [...]})

Frames (damiao.h): the host sends 30-byte can_send_frame (55 AA ..., can id at byte 13, data at 21), the
adapter answers 16-byte CAN_Receive_Frame (AA 11 08 id[4] data[8] 55). Each motor is a rigid
rotor (inertia J) driven by the MIT law kp (q* - q) + kd (dq* - dq) + tau, integrated in wall-clock
time between frames.
"""

from __future__ import annotations

import os
import pty
import select
import struct
import threading
import time
import tty

LIMITS = {"DM4310": (12.5, 30.0, 10.0), "DM4340": (12.5, 8.0, 28.0), "DM8009": (12.5, 45.0, 54.0)}


def _f2u(x, lo, hi, bits):
    x = min(max(x, lo), hi)
    return int((x - lo) / (hi - lo) * ((1 << bits) - 1))


def _u2f(u, lo, hi, bits):
    return u / ((1 << bits) - 1) * (hi - lo) + lo


class FakeMotor:
    def __init__(self, slave: int, master: int, kind: str, inertia: float = 0.01):
        self.slave, self.master, self.kind = slave, master, kind
        self.qmax, self.dqmax, self.taumax = LIMITS[kind]
        self.J = inertia
        self.q = self.dq = self.tau = 0.0
        self.enabled = False
        self.mode = 1
        self.cmd = (0.0, 0.0, 0.0, 0.0, 0.0)  # kp, kd, q*, dq*, tau
        self.regs = {10: 1}
        self.t = time.perf_counter()
        self.frames = 0

    def step(self):
        now = time.perf_counter()
        dt, self.t = min(now - self.t, 0.01), now
        kp, kd, qs, dqs, tff = self.cmd if self.enabled else (0, 0, 0, 0, 0)
        tau = kp * (qs - self.q) + kd * (dqs - self.dq) + tff
        self.tau = max(-self.taumax, min(self.taumax, tau))
        n = max(1, int(dt / 1e-4))
        for _ in range(n):  # semi-implicit Euler in small steps
            self.dq += (self.tau - 0.05 * self.dq) / self.J * (dt / n)
            self.q += self.dq * (dt / n)

    def feedback(self) -> bytes:
        err = 1 if self.enabled else 0
        q = _f2u(self.q, -self.qmax, self.qmax, 16)
        dq = _f2u(self.dq, -self.dqmax, self.dqmax, 12)
        t = _f2u(self.tau, -self.taumax, self.taumax, 12)
        return bytes([(err << 4) | (self.slave & 0xF), q >> 8, q & 0xFF, dq >> 4, ((dq & 0xF) << 4) | (t >> 8), t & 0xFF,
                      25, 30])


class FakeDamiao:
    def __init__(self, motors: dict[int, tuple[str, int]], reply_delay: float = 0.0):
        """reply_delay: s between a frame and its reply (a real adapter and motor take ~0.2-1 ms)."""
        self.reply_delay = reply_delay
        self.motors = {sid: FakeMotor(sid, master, kind) for sid, (kind, master) in motors.items()}
        self.master_fd, slave_fd = pty.openpty()
        tty.setraw(slave_fd)
        self.port = os.ttyname(slave_fd)
        self._slave_fd = slave_fd  # kept open so the pty stays up while the driver reopens it
        self.running = False
        self.unknown: list[tuple[int, bytes]] = []

    def __enter__(self):
        self.running = True
        self.thread = threading.Thread(target=self._loop, daemon=True)
        self.thread.start()
        return self

    def __exit__(self, *exc):
        self.running = False
        self.thread.join(1.0)
        os.close(self.master_fd)
        os.close(self._slave_fd)
        return False

    def _reply(self, can_id: int, data: bytes):
        if self.reply_delay:
            end = time.perf_counter() + self.reply_delay
            while time.perf_counter() < end:
                pass
        os.write(self.master_fd, bytes([0xAA, 0x11, 0x08]) + struct.pack("<I", can_id) + data + bytes([0x55]))

    def _loop(self):
        buf = b""
        while self.running:
            r, _, _ = select.select([self.master_fd], [], [], 0.01)
            if r:
                try:
                    buf += os.read(self.master_fd, 4096)
                except OSError:
                    return
            while True:
                i = buf.find(b"\x55\xaa")
                if i < 0 or len(buf) - i < 30:
                    buf = buf[i:] if i >= 0 else buf[-1:]
                    break
                frame, buf = buf[i:i + 30], buf[i + 30:]
                can_id = struct.unpack_from("<I", frame, 13)[0]
                self._handle(can_id, frame[21:29])

    def _handle(self, can_id: int, d: bytes):
        for m in self.motors.values():
            m.step()
        if can_id == 0x7FF:  # refresh / register access: data[0:2] = the motor's id
            m = self.motors.get(d[0] | (d[1] << 8))
            if m is None:
                return
            if d[2] == 0xCC:
                self._reply(m.master, m.feedback())
            elif d[2] in (0x33, 0x55):  # read / write a register: answered with its value
                rid = d[3]
                if d[2] == 0x55:
                    m.regs[rid] = struct.unpack_from("<I", d, 4)[0]
                    if rid == 10:
                        m.mode = m.regs[rid]
                self._reply(m.master, bytes([d[0], d[1], d[2], rid]) + struct.pack("<I", m.regs.get(rid, 0)))
            return
        base, sid = can_id & 0xF00, can_id & 0xFF
        m = self.motors.get(sid)
        if m is None:
            self.unknown.append((can_id, d))
            return
        m.frames += 1
        if d[:7] == b"\xff" * 7 and d[7] in (0xFC, 0xFD, 0xFE):
            m.enabled = d[7] == 0xFC
            if d[7] == 0xFD:
                m.cmd = (0.0, 0.0, 0.0, 0.0, 0.0)
        elif base == 0 and m.mode == 1:  # MIT
            q = (d[0] << 8) | d[1]
            dq = (d[2] << 4) | (d[3] >> 4)
            kp = ((d[3] & 0xF) << 8) | d[4]
            kd = (d[5] << 4) | (d[6] >> 4)
            t = ((d[6] & 0xF) << 8) | d[7]
            m.cmd = (_u2f(kp, 0, 500, 12), _u2f(kd, 0, 5, 12), _u2f(q, -m.qmax, m.qmax, 16),
                     _u2f(dq, -m.dqmax, m.dqmax, 12), _u2f(t, -m.taumax, m.taumax, 12))
        self._reply(m.master, m.feedback())
