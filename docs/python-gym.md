# Python / Gymnasium

`python/ap_embed_env.py` wraps the host-driven server (`examples/gym_server`, built on `Stepper`) as a Gymnasium environment. The real ArduCopter flies the Rust physics, and the agent acts through the RC sticks, as a pilot would.

```python
from ap_embed_env import ApEmbedHoverEnv
env = ApEmbedHoverEnv(ardupilot="~/ardupilot", model="sitl", target_alt=3.0)
obs, info = env.reset()
obs, reward, terminated, truncated, info = env.step(env.action_space.sample())
```

| | |
|---|---|
| action | `[roll, pitch, throttle, yaw]` in [−1, 1] → PWM 1000–2000, in ALT_HOLD |
| observation | `[alt, climb_rate, roll, pitch, yaw_rate, n, e, vn, ve, volt]` |
| reward | `−(alt − target)² − 0.1·|tilt| − 0.05·|climb rate|` |
| control step | 0.02 s (24 physics frames) |
| reset | fresh process, boot and arm (~60 sim-s, under a second of wall time) |

- Time only advances when you call `step()`.
- Runs are deterministic: the same action sequence gives identical observations.
- `python/demo_gym.py` flies a proportional agent to 3.000 ± 0.003 m, replays its actions, and checks the trajectories are bit-identical.

**ALT_HOLD has a throttle deadzone** (`THR_DZ` = 100 µs, i.e. ±0.2 of stick). Small throttle actions do nothing. The demo agent steps over it; a learning agent will discover it.

## Protocol (`gym_server`)

Newline-delimited JSON on stdin and stdout. The firmware's own `printf` output is moved to stderr so it can't corrupt the protocol.

```
server -> {"ready":true,"dt":0.000833}
client -> {"rc":[1500,1500,1000,1500,1000,1500,1000,1500],"frames":24}
server -> {"t":..,"pos":[n,e,d],"vel":[..],"q":[w,x,y,z],"gyro":[..],"volt":..,"amp":..,"hagl":..,"pwm":[..],"frames":N}
client -> {"quit":true}
```

Episodes need a fresh process, because ArduPilot can't re-initialise its singletons in place.
