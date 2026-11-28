# 2. Scripted, repeatable flights

**Goal:** fly the same flight twice and get *byte-identical* results, the property every experiment and regression test needs.

## A timeline

A scenario is a list of RC stick events at simulated times. This is the built-in `hop`:

```text
# t_s   channel   pwm
60.0    arm       1900
62.0    throttle  1850       # climb in ALT_HOLD
66.0    throttle  1500       # hold
98.0    mode      1900       # LAND
```

Channel names are `roll pitch throttle yaw mode arm`, or numbers 1–16. `params/scenario.parm` maps the mode switch: PWM 1000 = ALT_HOLD, 1300 = LOITER, 1900 = LAND. Write your own in a text file and pass `--timeline myflight.txt`.

## Run it

```bash
cd rust/ap-embed
target/release/examples/scenario --timeline hop --end 115 --trace truth.csv -- \
    --defaults $D,$P/scenario.parm --serial0 udpclient:127.0.0.1:14550 --speedup 1000
python3 ../../scripts/trace_summary.py truth.csv
```

In a few seconds of wall time you get `truth.csv` (the physics ground truth at every step) and `logs/00000001.BIN` (ArduPilot's own DataFlash log).

On **Windows**, `2-Scripted-flight.bat` runs the same timeline with the stock binary over JSON, with the 3D view open:

```bat
start bin\json_hover.exe --model sitl --timeline hop --web 127.0.0.1:8080
start ardupilot\ArduCopter.elf.exe --model JSON -w --defaults params\copter.parm,params\scenario.parm --serial0 udpclient:127.0.0.1:14550
```

## Prove it is deterministic

```bash
for r in a b; do mkdir -p $r && (cd $r && ../target/release/examples/scenario --timeline hop --end 115 \
    --trace truth.csv -- --defaults $D,$P/scenario.parm --serial0 udpclient:127.0.0.1:14550 --speedup 1000); done
cmp a/truth.csv b/truth.csv && echo identical
python3 ../../scripts/det_compare.py a/logs/00000001.BIN b/logs/00000001.BIN --until 112
```

Our run: identical traces, and 15,803 of 15,803 DataFlash records identical. In-process mode is deterministic because nothing depends on the wall clock or on thread scheduling. Over JSON (separate processes, UDP) the flight is repeatable to within sensor noise, but not bit-identical.

## Why it matters

- **Regression tests:** change a parameter or the model, rerun, `cmp`. Any difference is caused by your change.
- **Fair comparisons:** two controllers see exactly the same wind, noise and timing.
- **Debugging:** a crash at t = 87.3 s happens at t = 87.3 s every time.

See [Scenarios and determinism](../scenarios.md) for all options (`--box` obstacles, `--params` overrides, `--model indoor`).
