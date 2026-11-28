# 6. Tune a controller by learning (Python)

**Goal:** use the Gymnasium environment to let an optimizer tune a controller *against the real ArduCopter firmware*. We use the cross-entropy method (CEM), the simplest learning loop there is: sample controller gains, fly an episode with each, keep the best, refit, repeat. Swap in PPO or SAC from Stable-Baselines3 the same way.

## The environment

`ApEmbedHoverEnv` (in `python/ap_embed_env.py`) is a standard `gymnasium.Env`:

| | |
|---|---|
| action | 4 sticks in [−1, 1]: roll, pitch, throttle, yaw (ALT_HOLD mode) |
| observation | 10 values: altitude, climb rate, roll, pitch, yaw rate, north/east position, north/east velocity, battery voltage |
| reward | −(altitude error)² − 0.1·(\|roll\| + \|pitch\|) − 0.05·\|climb rate\| per step |
| step | 0.02 s of simulated time; the firmware does not move between steps |
| reset | starts a fresh firmware instance, replays the boot until the EKF is ready, and arms |

It runs the firmware either inside the Rust `gym_server` (Linux, macOS; fastest, bit-identical replay) or as a separate SITL binary over JSON (`sitl_exe=`, all platforms including Windows).

## The controller being tuned

A PD law on the throttle stick, with a step over ALT_HOLD's ±0.2 stick deadzone:

```python
{{#include ../../python/examples/tune_hover_cem.py:controller}}
```

## The learning loop

```python
{{#include ../../python/examples/tune_hover_cem.py:cem}}
```

## Run it

```bash
pip install gymnasium numpy
# Linux/macOS, firmware in-process (build the examples with --features link first)
python3 python/examples/tune_hover_cem.py --ardupilot $ARDUPILOT
```

```bat
rem Windows package: firmware as a separate process over JSON
python python\examples\tune_hover_cem.py --sitl ardupilot\ArduCopter.elf.exe --copter-parm params\copter.parm
```

Our run (4 iterations × 6 episodes of 6 s, 130 s wall time on 2 cores):

```text
iter 0: best return -1159.3, mean gains now kp=0.390 kd=0.211
iter 1: best return -1155.4, mean gains now kp=0.458 kd=0.226
iter 2: best return -1144.4, mean gains now kp=0.573 kd=0.216
iter 3: best return -1144.8, mean gains now kp=0.549 kd=0.135

tuned gains kp=0.549 kd=0.135: return -1144.9, final altitude 3.00 m (target 3.0)
```

From a deliberately poor start (`kp=0.2`), the worst first-round candidate ended at 0.81 m; the tuned controller holds 3.00 m. Most of the remaining negative return is the climb from the ground, which no controller can avoid.

## Why use the real firmware for learning?

A policy trained on a simplified model learns that model's quirks. Here the policy meets ArduCopter's real ALT_HOLD (deadzone, rate limits, EKF delay, motor mixing and saturation) at every step: what it learns is what the vehicle will do.

## Exercises

1. Add a gust from [Tutorial 3](03-wind-gust.md) during the episode and tune for disturbance rejection.
2. Replace CEM with `stable_baselines3.PPO("MlpPolicy", env)` and train on all four sticks.
3. Use `reset(seed=k)` with different seeds and check that the in-process backend replays episodes bit-identically.

Details in [Python / Gymnasium](../python-gym.md).
