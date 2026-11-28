# Tutorials

Each tutorial is a complete exercise: you run something, see a result and know what to change next. They build on each other but can be read alone. Every command and number here was run against the code in the repository.

| # | Tutorial | You will learn | Platform | Time |
|---|---|---|---|---|
| 1 | [First flight](01-first-flight.md) | run the simulator, connect a ground station, fly | Windows, Linux, macOS | 10 min |
| 2 | [Scripted, repeatable flights](02-scripted-flights.md) | RC timelines, ground-truth traces, bit-identical reruns | all | 15 min |
| 3 | [A wind gust](03-wind-gust.md) | write your own `Physics`, apply forces, measure a response | all | 20 min |
| 4 | [System identification](04-system-identification.md) | fit a model to a flight log and validate it | all | 20 min |
| 5 | [Indoor optical flow](05-indoor-optical-flow.md) | GPS-denied LOITER, rangefinder, obstacles | all | 15 min |
| 6 | [Tune a controller by learning](06-learning-cem.md) | the Gymnasium env, a cross-entropy-method loop | all (Python) | 15 min |
| 7 | [Hardware in the loop](07-hitl.md) | real flight controller firmware, simulated world | Linux, Windows | 30 min |
| 8 | [Browser classroom](08-browser-classroom.md) | the WebAssembly build, hosting it for students | any browser | 10 min |

## Conventions

Commands assume you are in the repository root, with two shell variables:

```bash
export ARDUPILOT=~/ardupilot                                   # your patched ArduPilot tree
D=$ARDUPILOT/Tools/autotest/default_params/copter.parm
P=$PWD/params
```

On Windows, use the release package instead: it contains `ArduCopter.elf.exe`, `params\copter.parm` and the tools in `bin\`, and the tutorials show the Windows command where it differs.

`--serial0 udpclient:127.0.0.1:14550` sends the firmware's MAVLink to UDP 14550, where any ground station can listen. Without it, SITL waits for a TCP connection on port 5760 before it starts.

Simulated time, not wall time, drives everything: a flight that takes 2 minutes in the air finishes in seconds with `--speedup 1000`.
