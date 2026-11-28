# ArduPilot upstream

The ArduPilot side lives in `ardupilot/patches/`: five commits on master `caa5f0d`, one subsystem each (ArduPilot's convention), +897 lines. Every commit builds.

| Commit | Content |
|---|---|
| `SITL: add Embed and EmbedSerial physics backends` | `SIM_Embed`, `SIM_EmbedSerial`, `ap_embed.h`, `SIM_config.h`, `Aircraft::height_agl_override()`, Python example host |
| `AP_HAL_SITL: register embed models and support in-process physics hosts` | model table (embed-serial before embed); exit/reboot reported to in-process hosts; height override |
| `AP_HAL: allow EmbedSerial as the Simulation-on-Hardware frame class` | include for `AP_SIM_FRAME_CLASS EmbedSerial` |
| `AP_HAL_ChibiOS: add CubeOrange-SimOnHW-Embed` | HITL board definition |
| `autotest: add EmbedSerialPhysics Copter test` | takeoff, hover, RTL with physics over a serial port |

```bash
cd ardupilot && git checkout caa5f0d && git am /path/to/rust-sitl/ardupilot/patches/*.patch
```

## Guarantees for existing users

- **New models are opt-in.**
- **HAL exit/reboot changes** apply only when a host registered in-process via `ap_embed_register()`. `EmbedSerial` registers through an internal function and keeps normal reboots.
- **`height_agl_override()`** defaults to `false`.

## Testing done

| Check | Result |
|---|---|
| `autotest.py test.Copter.EmbedSerialPhysics` | PASSED |
| `test.Copter.OpticalFlow`, `test.Copter.MAV_CMD_NAV_RETURN_TO_LAUNCH` | PASSED |
| `sitl` build at every commit | builds |
| `CubeOrange-SimOnHW-Embed` | builds |
| flake8 on touched Python | clean |

## Submitting

`ardupilot/PR_DESCRIPTION.md` is the draft PR text, including the open questions for reviewers. Before opening the PR:
1. Fork ArduPilot and rebase the series on current master.
2. Check that the commits carry your name (they do in this repository's history).
3. Re-run the autotests.
4. Push a branch to your fork and open the PR.

The series has **not been submitted**.
