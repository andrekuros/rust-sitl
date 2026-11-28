#!/usr/bin/env python3
"""
Minimal physics host for the SITL "embed-serial" backend (SIM_EmbedSerial),
in plain Python, to try the backend without any other tooling.

    # terminal 1: copter, physics over SERIAL5 (TCP server on 5765)
    sim_vehicle.py -v ArduCopter -f embed-serial:5 -A "--serial5 tcp:5765" \
        --add-param-file=Tools/autotest/default_params/copter.parm
    # terminal 2:
    python3 libraries/SITL/examples/Embed/embed_serial_host.py --tcp 127.0.0.1:5765

On hardware (a Simulation-on-Hardware build with AP_SIM_FRAME_CLASS
EmbedSerial), use --serial /dev/ttyUSB0 instead.

The structs are ap_embed_t (libraries/SITL/ap_embed.h), framed as
  0xA5 0x5A type seq len_lo len_hi payload crc_lo crc_hi   (crc = MAVLink x25)
AP_FLAKE8_CLEAN

The model is a rigid-body quad-X matching SITL's default frame (3 kg, 0.35 m,
hover at 39% thrust, MOT_THST_EXPO 0.65); set FRAME_TYPE 1 (X).
"""
import argparse
import math
import socket
import struct
import sys
import time

G = 9.80665
SERVO_FMT = "<Q32H4f"                                   # ap_servo_frame_t
STATE_FMT = "<d3d3d4d3d3dI6fff12ff3f16Hf"                # ap_vehicle_state_t (v2), no padding
SERVO_LEN, STATE_LEN = struct.calcsize(SERVO_FMT), struct.calcsize(STATE_FMT)
HAS_BATTERY, HAS_RC = 1 << 8, 1 << 12


def x25(data, crc=0xFFFF):
    for b in data:
        t = (b ^ (crc & 0xFF)) & 0xFF
        t = (t ^ (t << 4)) & 0xFF
        crc = ((crc >> 8) ^ (t << 8) ^ (t << 3) ^ (t >> 4)) & 0xFFFF
    return crc


class Quad:
    def __init__(self, dt=1.0 / 1200):
        self.m, diag, hover, self.expo = 3.0, 0.35, 0.39, 0.65
        self.arm = diag / 2 / math.sqrt(2)
        r2 = (diag / 2) ** 2
        self.inertia = (self.m * 0.25 * r2, self.m * 0.25 * r2, self.m * 0.5 * r2)
        self.tmax = self.m * G / 4 / hover
        self.dt, self.t = dt, 0.0
        self.pos, self.vel, self.w = [0.0] * 3, [0.0] * 3, [0.0] * 3
        self.q = [1.0, 0.0, 0.0, 0.0]
        self.motor = [0.0] * 4

    @staticmethod
    def rot(q, v, inverse=False):
        w, x, y, z = q
        if inverse:
            x, y, z = -x, -y, -z
        return [(1 - 2 * (y * y + z * z)) * v[0] + 2 * (x * y - w * z) * v[1] + 2 * (x * z + w * y) * v[2],
                2 * (x * y + w * z) * v[0] + (1 - 2 * (x * x + z * z)) * v[1] + 2 * (y * z - w * x) * v[2],
                2 * (x * z - w * y) * v[0] + 2 * (y * z + w * x) * v[1] + (1 - 2 * (x * x + y * y)) * v[2]]

    def step(self, pwm):
        dt = self.dt
        thrust = []
        for i in range(4):
            lo, hi = 1150.0, 1950.0                     # MOT_SPIN_MIN/MAX 0.15/0.95
            c = 0.0 if pwm[i] < lo else min(1.0, (pwm[i] - lo) / (hi - lo))
            self.motor[i] += (c - self.motor[i]) * min(1.0, dt / 0.02)
            m = self.motor[i]
            thrust.append(self.tmax * ((1 - self.expo) * m + self.expo * m * m))
        # quad-X, ArduCopter motor order 1 FR, 2 BL, 3 FL, 4 BR; 1,2 spin CCW
        pos = ((1, 1), (-1, -1), (1, -1), (-1, 1))
        spin = (1, 1, -1, -1)
        tau = [sum(-pos[i][1] * self.arm * thrust[i] for i in range(4)),
               sum(pos[i][0] * self.arm * thrust[i] for i in range(4)),
               sum(spin[i] * 0.02 * thrust[i] for i in range(4))]
        for k in range(3):
            self.w[k] += tau[k] / self.inertia[k] * dt
        w0, x, y, z = self.q
        p, q_, r = self.w
        dq = (-0.5 * (x * p + y * q_ + z * r), 0.5 * (w0 * p + y * r - z * q_),
              0.5 * (w0 * q_ + z * p - x * r), 0.5 * (w0 * r + x * q_ - y * p))
        self.q = [self.q[k] + dq[k] * dt for k in range(4)]
        n = math.sqrt(sum(v * v for v in self.q))
        self.q = [v / n for v in self.q]
        vb = self.rot(self.q, self.vel, inverse=True)
        f_body = [-0.3 * vb[0] / self.m, -0.3 * vb[1] / self.m, (-sum(thrust) - 0.3 * vb[2]) / self.m]
        fe = self.rot(self.q, f_body)
        acc = [fe[0], fe[1], fe[2] + G]
        if self.pos[2] >= 0 and acc[2] >= 0:            # on the ground
            acc, self.vel, self.w, self.pos[2] = [0.0] * 3, [0.0] * 3, [0.0] * 3, 0.0
        for k in range(3):
            self.vel[k] += acc[k] * dt
            self.pos[k] += self.vel[k] * dt
        if self.pos[2] > 0:
            self.pos[2], self.vel[2] = 0.0, min(self.vel[2], 0.0)
        self.t += dt
        sf = self.rot(self.q, [acc[0], acc[1], acc[2] - G], inverse=True)
        rng = [max(0.0, -self.pos[2])] + [float("nan")] * 5
        return struct.pack(STATE_FMT, self.t, *self.pos, *self.vel, *self.q, *self.w, *sf,
                           HAS_BATTERY | 1, *rng, 12.6, 5.0 + 30.0 * (sum(thrust) / (4 * self.tmax)) ** 1.5,
                           *([0.0] * 12), 0.0, 0.0, 0.0, 0.0, *([0] * 16), 0.0)


def serve(stream_read, stream_write):
    quad, buf, frames = Quad(), b"", 0
    while True:
        chunk = stream_read()
        if not chunk:
            return frames
        buf += chunk
        while True:
            i = buf.find(b"\xA5\x5A")
            if i < 0:
                buf = buf[-1:]
                break
            buf = buf[i:]
            if len(buf) < 6:
                break
            kind, seq, length = buf[2], buf[3], buf[4] | (buf[5] << 8)
            if kind != 1 or length != SERVO_LEN:
                buf = buf[2:]
                continue
            if len(buf) < 8 + length:
                break
            frame, buf = buf[:8 + length], buf[8 + length:]
            if x25(frame[2:6 + length]) != (frame[6 + length] | (frame[7 + length] << 8)):
                continue
            fields = struct.unpack(SERVO_FMT, frame[6:6 + length])
            state = quad.step(fields[1:33])
            hdr = bytes([2, seq, STATE_LEN & 0xFF, STATE_LEN >> 8])
            crc = x25(hdr + state)
            stream_write(b"\xA5\x5A" + hdr + state + bytes([crc & 0xFF, crc >> 8]))
            frames += 1
            if frames % 12000 == 0:
                print(f"t={quad.t:7.1f}s alt={-quad.pos[2]:6.2f} m pwm={fields[1:5]}", flush=True)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--tcp", help="host:port of the SITL serial port (e.g. 127.0.0.1:5765)")
    ap.add_argument("--serial", help="serial device of a Simulation-on-Hardware board")
    a = ap.parse_args()
    assert STATE_LEN == 272, STATE_LEN  # sizeof(ap_vehicle_state_t), ABI v2
    if a.tcp:
        host, port = a.tcp.rsplit(":", 1)
        # SITL opens the port once the firmware is up, and a reboot re-executes
        # it: keep (re)connecting, starting a fresh vehicle each time
        while True:
            deadline = time.time() + 120
            while True:
                try:
                    s = socket.create_connection((host, int(port)))
                    break
                except OSError:
                    if time.time() > deadline:
                        return 1
                    time.sleep(0.2)
            s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            try:
                print("frames served:", serve(lambda: s.recv(4096), s.sendall), flush=True)
            except OSError:
                pass
            s.close()
    elif a.serial:
        import os
        import termios
        import tty
        fd = os.open(a.serial, os.O_RDWR | os.O_NOCTTY)
        tty.setraw(fd)
        termios.tcflush(fd, termios.TCIOFLUSH)
        print("frames served:", serve(lambda: os.read(fd, 4096), lambda b: os.write(fd, b)))
    else:
        ap.print_help()
        return 2
    return 0


if __name__ == "__main__":
    sys.exit(main())
