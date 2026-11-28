# Target: PX4

`Px4Link` (`src/px4_link.rs`) implements the PX4 simulator interface that Gazebo-classic and jMAVSim use. PX4's `simulator_mavlink` connects to TCP 4560 and runs in **lockstep**: its clock is the `time_usec` of every HIL_SENSOR, and it answers with HIL_ACTUATOR_CONTROLS.

```bash
# build PX4 once
git clone --recursive https://github.com/PX4/PX4-Autopilot && cd PX4-Autopilot
pip install -r Tools/setup/requirements.txt
make px4_sitl_default

# run: physics first (listens on 4560), then PX4 with an airframe that uses simulator_mavlink
px4_hover [--web 127.0.0.1:8080|off] [--seed 1]
(cd build/px4_sitl_default/rootfs && PX4_SIM_MODEL=gazebo-classic_iris ../bin/px4 -d ../etc)

python3 scripts/px4_flight_test.py --conn udpin:0.0.0.0:14550 --alt 5 --hold 15
```

Verified on PX4 main `91e37e39`: takeoff, hover at 5.00 m, land.

## What PX4 gets

PX4 adds **no** sensor errors in this mode, so the link builds the sensor set from ground truth and adds noise from a seeded generator, which keeps runs reproducible:

| Message | Rate | Content |
|---|---|---|
| HIL_SENSOR | every step (250 Hz) | accel and gyro (+ noise), magnetometer (earth field rotated into body), ISA barometric pressure and altitude, temperature |
| HIL_GPS | 10 Hz | lat/lon/alt from NED, velocities, course; fix 3, 12 satellites |
| HIL_STATE_QUATERNION | 50 Hz | ground truth |
| HEARTBEAT | 1 Hz | simulator heartbeat |

Home and magnetic field default to PX4's SITL home (Zurich), using jMAVSim's field with 3.3° declination so EKF2's heading checks pass. Change `Px4Home` for another site.

## Motor model for PX4

PX4 outputs thrust commands 0..1 that already include idle, and its default rotor model (`THR_MDL_FAC = 0`) assumes thrust is linear in the command. So `px4_hover` sets `spin_min = 0`, `spin_max = 1` and `thrust_expo = 0`, and runs the physics at 250 Hz.

Consistency check: the model was designed to hover at 0.39 at 15.4 V. PX4 converged to 0.352 at ~16.2 V, which equals 0.39 × (15.4/16.2)².

## MAVLink

`src/mavlink_min.rs` is a dependency-free MAVLink v2 codec for exactly these messages. `tests/mavlink_vs_pymavlink.rs` checks that its output is **byte-identical** to pymavlink's for the same messages.
