rust-sitl for Windows
=====================

Real ArduCopter firmware (built for Windows) flying Rust vehicle physics.
No WSL, no Linux, no compiler needed. Unzip anywhere and double-click:

  1-Fly-with-Mission-Planner.bat   simulator + 3D view; fly it from Mission Planner
                                   or QGroundControl (UDP 14550)
  2-Scripted-flight.bat            a whole automatic flight, no ground station needed
  3-Browser-simulator.bat          everything inside your browser (WebAssembly)
  4-HITL-bridge.bat                hardware-in-the-loop with a real flight controller
  5-Python-gym-demo.bat            reinforcement-learning environment demo (needs Python)

Contents
  ardupilot\   ArduCopter.elf.exe (ArduPilot SITL, Cygwin build, with the rust-sitl
               patches) and the cyg*.dll files it needs. GPLv3, source:
               https://github.com/ArduPilot/ardupilot + ardupilot/patches in the repo
  bin\         json_hover.exe (physics + 3D view), gym_server.exe (RL), hitl_bridge.exe,
               px4_hover.exe (PX4 physics; PX4 itself needs Linux/WSL), serve_web.exe,
               gust.exe (wind-gust disturbance experiment, tutorial 3)
  params\      ArduPilot parameter files (X frame, scenarios, indoor 18650 quad, optical flow)
  web-wasm\    the browser build
  python\      Gymnasium environment, tools (sysid.py, compare_traces.py, ...) and
               examples\tune_hover_cem.py (tutorial 6)

Windows Firewall may ask about network access the first time: everything talks over
127.0.0.1 (this computer only), so "private networks" is enough.

On Windows, firmware and physics run as two programs talking over UDP (about 50x real
time when run flat out). The fastest in-process mode is Linux/macOS only; the browser
build runs everywhere.

Documentation and tutorials: https://andrekuros.github.io/rust-sitl/
