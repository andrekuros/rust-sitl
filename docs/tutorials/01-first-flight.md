# 1. First flight

**Goal:** the real ArduCopter firmware flying the Rust quad, watched in a 3D view and flown from a ground station.

## Option A — Windows, nothing to install

1. Get `rust-sitl-windows-x64.zip` from [Downloads](../downloads.md) and unzip it anywhere.
2. Double-click **`1-Fly-with-Mission-Planner.bat`**. Two windows open (the firmware and the physics) and your browser shows the 3D view.
3. Open Mission Planner or QGroundControl. Both connect automatically on UDP 14550.
4. Wait for "EKF3 IMU0 is using GPS" (about 30 s of simulated time), then in the ground station: mode **GUIDED**, **Arm**, **Takeoff** to 5 m.

If Windows Firewall asks, "private networks" is enough: everything talks over 127.0.0.1.

**With ITA-DS:** its Windows download includes this simulator. Open the **Simulator** tab, click **Start vehicle**, and fly from **Fly**; see [Ground station: ITA-DS](../ita-ds.md).

No ground station? Double-click **`2-Scripted-flight.bat`** instead: it flies a whole takeoff–hover–land on its own and prints the result.

## Option B — Linux or macOS

Build once (details in [Getting started](../getting-started.md)):

```bash
cd $ARDUPILOT && git am /path/to/rust-sitl/ardupilot/patches/*.patch && ./waf configure --board sitl && ./waf copter
/path/to/rust-sitl/scripts/make_embed_lib.sh $ARDUPILOT /tmp/embed-lib
cd /path/to/rust-sitl/rust/ap-embed
AP_EMBED_LIB=/tmp/embed-lib/libarducopter_embed.a cargo build --release --features link --examples
```

Then fly. The firmware runs *inside* the Rust process:

```bash
target/release/examples/hover --defaults $D,$P/quad_x.parm \
    --serial0 udpclient:127.0.0.1:14550 --speedup 1
```

Open <http://127.0.0.1:8080> for the 3D view and connect any ground station on UDP 14550. Or let a script fly it:

```bash
python3 scripts/flight_test.py --conn udpin:0.0.0.0:14550 --alt 5 --hold 15
```

## What you are looking at

- Every sensor sample the EKF sees (IMU, baro, GPS, compass) comes from ArduPilot's own SITL sensor models, fed by the Rust physics state.
- The physics steps at 1200 Hz in lockstep with the firmware scheduler: nothing is lost when the PC is busy, and `--speedup` only changes how fast simulated time passes.
- The motors panel shows the PWM ArduCopter commands. Watch it while you yaw: the diagonal pairs split.

## Try next

- Change `--speedup 1` to `--speedup 10` and fly a mission: it takes a tenth of the time.
- Edit `params/quad_x.parm`, restart and see the effect (try `ATC_ANG_RLL_P 2`).
- Go on to [Tutorial 2](02-scripted-flights.md) to make a flight you can replay exactly.
