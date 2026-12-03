# Ground station: ITA-DS

[ITA-DS](https://github.com/andrekuros/itads) (ITA Drone Suite) is a ground station for ArduPilot and PX4 built around plugins. Its built-in **Simulator** page starts rust-sitl vehicles and connects them, so you can fly, plan, tune and teach without hardware, on **Windows without WSL** as well as Linux and macOS.

![ITA-DS Simulator page with a rust-sitl vehicle flying](images/itads-simulator.png)

## On Windows

The Windows downloads of ITA-DS include this repository's Windows package as `simulator\`. Open ITA-DS, go to **Simulator** and click **Start vehicle**. Then on **Fly**: GUIDED, Arm, Takeoff.

With an ITA-DS build that does not include it, unzip `rust-sitl-windows-x64.zip` (from [Downloads](downloads.md)) into `C:\Users\<you>\itads-data\sim\`.

## What it runs

For each vehicle, ITA-DS starts the same two programs that `2-Scripted-flight.bat` uses: `ArduCopter.elf.exe --model JSON` and `json_hover.exe`. It then connects to the firmware's MAVLink port.

| | Vehicle N |
|---|---|
| MAVLink | TCP 5760 + 10N (system id N + 1) |
| firmware ↔ physics (JSON) | UDP 9002 + 10N |
| 3D view | http://127.0.0.1:8100+N |

Models: `quad` (ArduPilot's default quad, `--model sitl`) and `indoor` (2S 18650 quad, with GPS or optical flow). It flies at real time by default, and up to 10×.

## On Linux or macOS

Make a folder with the package layout, linking to your builds, and point ITA-DS at it with `[plugin.sim] dir` or `ITADS_SIM_DIR`:

```text
<folder>/ardupilot/arducopter    -> $ARDUPILOT/build/sitl/bin/arducopter
<folder>/bin/json_hover          -> rust/ap-embed/target/release/examples/json_hover
<folder>/params/                 copter.parm (from ArduPilot) + params/*.parm
```

## Scripts, scenarios and learning

ITA-DS is for flying interactively and through its API (`sim.start`, `flight.arm`, …). For repeatable scripted flights, bit-identical runs, system identification and reinforcement learning, use rust-sitl directly ([Tutorials](tutorials/index.md)). It is the same firmware and the same physics.
