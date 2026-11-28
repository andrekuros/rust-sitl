#!/usr/bin/env python3
"""Exercise ApEmbedHoverEnv: a simple proportional "agent" flies to 3 m on
the real ArduCopter, then the same action sequence is replayed to show the
environment is deterministic.

    python3 python/demo_gym.py --ardupilot ~/ardupilot [--model indoor]
"""
import argparse
import os
import sys
import tempfile
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from ap_embed_env import ApEmbedHoverEnv  # noqa: E402


def policy(obs, target):
    alt, vz = obs[0], obs[1]
    thr = np.clip(0.6 * (target - alt) - 0.4 * vz, -0.6, 0.6)  # stick = ALT_HOLD climb-rate command
    # ALT_HOLD ignores sticks inside its deadzone (THR_DZ = 100 us = 0.2 of
    # stick); step over it so small corrections still act (a learned agent
    # would discover this itself)
    if abs(thr) > 0.01:
        thr = np.sign(thr) * (0.2 + abs(thr))
    return np.array([0.0, 0.0, thr, 0.0], dtype=np.float32)


def episode(env, actions=None, steps=600):
    obs, info = env.reset(seed=0)
    taken, traj, ret = [], [obs], 0.0
    for k in range(steps):
        a = actions[k] if actions is not None else policy(obs, env.target_alt)
        obs, r, term, trunc, info = env.step(a)
        taken.append(a)
        traj.append(obs)
        ret += r
        if term or trunc:
            break
    return np.array(taken), np.array(traj), ret, info


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--ardupilot", default=os.environ.get("ARDUPILOT", "~/ardupilot"))
    ap.add_argument("--model", default="sitl")
    ap.add_argument("--sitl", help="ArduCopter SITL binary for the JSON backend (required on Windows)")
    ap.add_argument("--copter-parm", help="path to copter.parm (default: from --ardupilot)")
    a = ap.parse_args()
    work = tempfile.mkdtemp(prefix="gym_")
    env = ApEmbedHoverEnv(ardupilot=a.ardupilot, model=a.model, target_alt=3.0, workdir=work,
                          sitl_exe=a.sitl, copter_parm=a.copter_parm)
    try:
        t0 = time.time()
        actions, traj, ret, info = episode(env)
        wall = time.time() - t0
        alt = traj[:, 0]
        print(f"episode 1: {len(actions)} steps ({len(actions) * env.control_dt:.0f} sim-s) in {wall:.1f}s wall, "
              f"return {ret:.1f}")
        for s in (0, 50, 100, 200, 300, 450, len(alt) - 1):
            print(f"   step {s:4d}: alt {alt[s]:5.2f} m  climb {traj[s, 1]:5.2f} m/s  V {traj[s, 9]:5.2f}")
        hold = alt[-150:]
        print(f"   last 3 s: alt {hold.mean():.3f} ± {hold.std():.3f} m (target 3.0)")

        actions2, traj2, ret2, _ = episode(env, actions=actions)
        same = np.array_equal(traj, traj2)
        print(f"episode 2 (replayed actions): identical observations = {same}  "
              f"(max diff {np.abs(traj - traj2).max():.2e})")
        ok = abs(hold.mean() - 3.0) < 0.2 and same
        print("PASS" if ok else "FAIL")
        return 0 if ok else 1
    finally:
        env.close()


if __name__ == "__main__":
    sys.exit(main())
