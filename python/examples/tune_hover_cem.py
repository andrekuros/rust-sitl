#!/usr/bin/env python3
"""Tune a hover controller against the real ArduCopter firmware with the
cross-entropy method (CEM) — the simplest "learning" loop: sample controller
gains, fly an episode with each, keep the best, refit, repeat.

The controller commands the ALT_HOLD throttle stick:
    stick = kp * (target - alt) - kd * climb_rate      (+ deadzone step-over)

    python3 python/examples/tune_hover_cem.py --ardupilot ~/ardupilot           # Linux/macOS
    python python\\examples\\tune_hover_cem.py --sitl ardupilot\\ArduCopter.elf.exe \\
        --copter-parm params\\copter.parm                                         # Windows package
"""
import argparse
import os
import sys
import tempfile
import time

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from ap_embed_env import ApEmbedHoverEnv  # noqa: E402


# ANCHOR: controller
def controller(gains, obs, target):
    kp, kd = gains
    alt, climb = obs[0], obs[1]
    stick = float(np.clip(kp * (target - alt) - kd * climb, -0.6, 0.6))
    if abs(stick) > 0.01:                      # ALT_HOLD ignores |stick| < 0.2
        stick = float(np.sign(stick)) * (0.2 + abs(stick))
    return np.array([0.0, 0.0, stick, 0.0], dtype=np.float32)
# ANCHOR_END: controller


def episode_return(env, gains, steps):
    obs, _ = env.reset(seed=0)
    total = 0.0
    for _ in range(steps):
        obs, r, term, trunc, _ = env.step(controller(gains, obs, env.target_alt))
        total += r
        if term or trunc:
            break
    return total, obs


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--ardupilot", default=os.environ.get("ARDUPILOT", "~/ardupilot"))
    ap.add_argument("--sitl", help="SITL binary for the JSON backend (required on Windows)")
    ap.add_argument("--copter-parm")
    ap.add_argument("--iterations", type=int, default=4)
    ap.add_argument("--population", type=int, default=6)
    ap.add_argument("--elites", type=int, default=2)
    ap.add_argument("--steps", type=int, default=300, help="control steps per episode (0.02 s each)")
    ap.add_argument("--seed", type=int, default=1)
    a = ap.parse_args()

    rng = np.random.default_rng(a.seed)
    env = ApEmbedHoverEnv(ardupilot=a.ardupilot, sitl_exe=a.sitl, copter_parm=a.copter_parm,
                          target_alt=3.0, max_steps=a.steps, workdir=tempfile.mkdtemp(prefix="cem_"))
    mean, std = np.array([0.2, 0.1]), np.array([0.3, 0.3])   # deliberately poor starting guess
    t0 = time.time()
    try:
        # ANCHOR: cem
        for it in range(a.iterations):
            cands = np.abs(rng.normal(mean, std, size=(a.population, 2)))
            scores = []
            for g in cands:
                ret, obs = episode_return(env, g, a.steps)
                scores.append(ret)
                print(f"  iter {it}  kp={g[0]:.3f} kd={g[1]:.3f}  return={ret:9.1f}  final alt={obs[0]:.2f} m",
                      flush=True)
            elite = cands[np.argsort(scores)[-a.elites:]]
            mean, std = elite.mean(axis=0), elite.std(axis=0) + 0.02
            print(f"iter {it}: best return {max(scores):.1f}, mean gains now kp={mean[0]:.3f} kd={mean[1]:.3f}",
                  flush=True)
        # ANCHOR_END: cem
        final, obs = episode_return(env, mean, a.steps)
        print(f"\ntuned gains kp={mean[0]:.3f} kd={mean[1]:.3f}: return {final:.1f}, final altitude "
              f"{obs[0]:.2f} m (target 3.0), {time.time() - t0:.0f} s wall")
    finally:
        env.close()


if __name__ == "__main__":
    main()
