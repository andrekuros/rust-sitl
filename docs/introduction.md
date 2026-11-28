# rust-sitl

**Real autopilot firmware, Rust vehicle physics.** rust-sitl replaces the physics side of ArduPilot SITL with a small, fast, testable Rust crate (`ap-embed`) and keeps everything else real: EKF3, the controllers, flight modes, MAVLink, parameters and SITL's sensor models run unchanged. The same physics drives ArduPilot in-process, ArduPilot over JSON, PX4, a WebAssembly build in the browser and a real flight controller over serial.

![The live 3D view during a hover](images/ui-hover.png)

## Start here

| You want to… | Go to |
|---|---|
| see it fly right now, with nothing installed | [Live simulator](simulator.md) |
| fly it on Windows, no WSL, no compiler | [Downloads](downloads.md), then [Tutorial 1](tutorials/01-first-flight.md) |
| build it on Linux or macOS | [Getting started](getting-started.md) |
| learn it step by step | [Tutorials](tutorials/index.md) |
| write your own vehicle model | [Physics models](physics-models.md) and [Tutorial 3](tutorials/03-wind-gust.md) |
| train or tune controllers in Python | [Tutorial 6](tutorials/06-learning-cem.md) and [Python / Gymnasium](python-gym.md) |

## What it does

| Target | How it connects | Status |
|---|---|---|
| ArduPilot, in-process | firmware linked into the Rust program (C ABI, `--model embed`) | flies; scripted flights bit-identical |
| ArduPilot, separate process | stock binary over the JSON/UDP backend | flies, no patch needed |
| PX4 | PX4's simulator MAVLink, lockstep TCP 4560 | flies |
| Browser | ArduCopter + Rust physics in one WebAssembly module | flies at 1× in Chrome |
| Real flight controller (HITL) | `EmbedSerial` backend ↔ `hitl_bridge` on the PC | firmware builds; not yet run on a board |
| Python / RL | host-driven stepping as a Gymnasium env | works; replay bit-identical |

## Headline results

Measured on a 2-core cloud VM; methods in [Results](results.md).

- **Speed:** 127× real time with firmware and physics in one process (stock SITL: 117×).
- **Determinism:** a scripted flight run twice gives byte-identical ground truth and 15,803 of 15,803 identical DataFlash records.
- **System identification:** recovers pack resistance (−0.0%), thrust coefficient (−1.0%) and thrust expo (−2.3%) from one flight log.
- **Indoor, GPS-denied:** optical-flow LOITER holds position with EKF height error ≤ 4 cm.

## About this site

This site is rebuilt from the repository on every push to `main`, so it always matches the code. The downloads and the live simulator come from the latest successful package build. Pages have an **edit** button (top right) that opens the source on GitHub.

rust-sitl is GPLv3, like ArduPilot. It was started by André Rossi Kuroswiski for the *Brazilian Drone for Research* project.
