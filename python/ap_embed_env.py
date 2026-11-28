"""Gymnasium environment around the ap-embed host-driven server.

The real ArduCopter firmware flies the Rust physics; the agent acts through
the RC sticks (as a pilot would), in ALT_HOLD by default. Time only advances
when `step()` is called, and runs are deterministic: the same action sequence
gives the same observations, bit for bit.

    from ap_embed_env import ApEmbedHoverEnv
    env = ApEmbedHoverEnv(server="rust/ap-embed/target/release/examples/gym_server",
                          ardupilot="~/ardupilot")
    obs, info = env.reset()
    obs, reward, terminated, truncated, info = env.step(env.action_space.sample())

Backends (same API):
  * in-process (Linux/macOS, server built with --features link): fastest.
  * JSON (any OS, incl. Windows): pass `sitl_exe=` the ArduCopter SITL binary
    (e.g. ArduCopter.elf.exe from the Windows release); the server starts it
    with --model JSON and holds each reply until you step. Chosen
    automatically on Windows.

Episodes: ArduPilot can't re-initialise in-process (global singletons), so
`reset()` starts a fresh server process and replays the boot to an armed,
on-the-ground vehicle (~60 sim-s).
"""
import json
import math
import os
import subprocess
import sys

import numpy as np

try:
    import gymnasium as gym
    from gymnasium import spaces
    _Base = gym.Env
except ImportError:  # works without gymnasium, minus the spaces
    gym, spaces, _Base = None, None, object

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)


class ApEmbedClient:
    """Thin client for examples/gym_server (newline JSON over pipes)."""

    def __init__(self, server, sitl_args, model="sitl", cwd=None, sitl_exe=None):
        backend = ["--sitl", sitl_exe] if sitl_exe else []
        self.p = subprocess.Popen([server, "--model", model] + backend + ["--"] + list(sitl_args),
                                  stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                  stderr=subprocess.DEVNULL, cwd=cwd, text=True, bufsize=1)
        first = self.p.stdout.readline()
        if not first.strip():
            raise RuntimeError(
                f"{server} exited before it was ready. Without sitl_exe= it needs the firmware linked in "
                "(cargo build --release --features link --examples, Linux/macOS); otherwise pass sitl_exe= "
                "(the ArduCopter SITL binary) to use the JSON backend.")
        hello = json.loads(first)
        assert hello.get("ready"), hello
        self.dt = hello["dt"]

    def step(self, rc, frames):
        self.p.stdin.write(json.dumps({"rc": [int(v) for v in rc], "frames": int(frames)}) + "\n")
        self.p.stdin.flush()
        line = self.p.stdout.readline()
        if not line:
            raise RuntimeError("server exited")
        return json.loads(line)

    def close(self):
        if self.p.poll() is None:
            try:
                self.p.stdin.write('{"quit":true}\n')
                self.p.stdin.flush()
                self.p.wait(timeout=2)
            except Exception:
                self.p.kill()
                self.p.wait()


def quat_to_euler(q):
    w, x, y, z = q
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return roll, pitch, yaw


class ApEmbedHoverEnv(_Base):
    """Reach and hold `target_alt` (m) with stick inputs in ALT_HOLD.

    action      : [roll, pitch, throttle, yaw] in [-1, 1] -> PWM 1000..2000
    observation : [alt, climb_rate, roll, pitch, yaw_rate, n, e, vn, ve, volt]
    reward      : -(alt error)^2 - 0.1 |tilt| - 0.05 |climb rate| per step
    """

    metadata = {"render_modes": []}
    RC_NEUTRAL = [1500, 1500, 1000, 1500, 1000, 1500, 1000, 1500]  # thr low, mode slot 1, disarmed

    def __init__(self, server=None, ardupilot=None, model="sitl", target_alt=3.0,
                 control_dt=0.02, max_steps=1500, extra_params=(), workdir=None,
                 sitl_exe=None, copter_parm=None):
        exe = ".exe" if sys.platform == "win32" else ""
        candidates = [os.path.join(REPO, "bin", f"gym_server{exe}"),  # Windows release package
                      os.path.join(REPO, f"rust/ap-embed/target/release/examples/gym_server{exe}")]
        self.server = server or next((c for c in candidates if os.path.exists(c)), candidates[-1])
        # JSON backend: required on Windows (no in-process firmware there)
        self.sitl_exe = sitl_exe or os.environ.get("ARDUCOPTER_SITL")
        if sys.platform == "win32" and not self.sitl_exe:
            raise ValueError("on Windows pass sitl_exe= (ArduCopter.elf.exe) or set ARDUCOPTER_SITL")
        if self.sitl_exe:
            # the server runs SITL in a scratch directory: make paths absolute
            self.sitl_exe = os.path.abspath(self.sitl_exe)
        ap = os.path.expanduser(ardupilot or os.environ.get("ARDUPILOT", "~/ardupilot"))
        copter_parm = copter_parm or os.environ.get("COPTER_PARM") or \
            os.path.join(ap, "Tools/autotest/default_params/copter.parm")
        parms = [os.path.abspath(copter_parm), os.path.join(REPO, "params/scenario.parm")]
        if model == "indoor":
            parms.append(os.path.join(REPO, "params/indoor_18650.parm"))
        parms += [os.path.abspath(x) for x in extra_params]
        self.sitl_args = ["--defaults", ",".join(parms), "--speedup", "1000",
                          "--serial0", "udpclient:127.0.0.1:14598"]
        self.model, self.target_alt = model, target_alt
        self.control_dt, self.max_steps = control_dt, max_steps
        self.workdir = workdir
        self.client = None
        if spaces is not None:
            self.action_space = spaces.Box(-1.0, 1.0, shape=(4,), dtype=np.float32)
            self.observation_space = spaces.Box(-np.inf, np.inf, shape=(10,), dtype=np.float32)

    # -- helpers
    def _obs(self, s):
        roll, pitch, _ = quat_to_euler(s["q"])
        return np.array([-s["pos"][2], -s["vel"][2], roll, pitch, s["gyro"][2],
                         s["pos"][0], s["pos"][1], s["vel"][0], s["vel"][1], s["volt"]], dtype=np.float32)

    def _advance(self, rc, seconds):
        n = max(1, int(round(seconds / self.client.dt)))
        return self.client.step(rc, n)

    # -- gym API
    def reset(self, *, seed=None, options=None):
        if _Base is not object:
            super().reset(seed=seed)
        if self.client:
            self.client.close()
        self.client = ApEmbedClient(self.server, self.sitl_args, self.model, cwd=self.workdir,
                                    sitl_exe=self.sitl_exe)
        rc = list(self.RC_NEUTRAL)
        self._advance(rc, 58.0)          # boot, EKF + GPS settle
        rc[6] = 1900                     # arm switch
        s = self._advance(rc, 2.0)
        self.rc, self.steps, self.last = rc, 0, s
        return self._obs(s), {"t": s["t"], "armed_pwm": s["pwm"]}

    def step(self, action):
        a = np.clip(np.asarray(action, dtype=float), -1, 1)
        rc = list(self.rc)
        rc[0], rc[1], rc[3] = (int(1500 + 500 * a[i]) for i in (0, 1, 3))
        rc[2] = int(1500 + 500 * a[2])
        s = self._advance(rc, self.control_dt)
        self.last, self.steps = s, self.steps + 1
        o = self._obs(s)
        alt, vz, roll, pitch = o[0], o[1], o[2], o[3]
        reward = -(alt - self.target_alt) ** 2 - 0.1 * (abs(roll) + abs(pitch)) - 0.05 * abs(vz)
        terminated = bool(abs(roll) > 1.0 or abs(pitch) > 1.0)  # > ~57 deg: crashed / lost
        truncated = self.steps >= self.max_steps
        return o, float(reward), terminated, truncated, {"t": s["t"], "pwm": s["pwm"]}

    def close(self):
        if self.client:
            self.client.close()
            self.client = None
