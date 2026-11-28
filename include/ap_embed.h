/*
 * ap_embed.h — C ABI for running ArduPilot SITL firmware in-process,
 * with vehicle physics supplied by a host program (e.g. a Rust simulator).
 *
 * Build the firmware with:  -DAP_MAIN=ap_main -DAP_SIM_EMBED_ENABLED=1 -fPIC
 * and start it with the model "embed" (argv: --model embed ...).
 *
 * Control flow (unchanged from stock SITL):
 *   the firmware owns its main loop. Whenever the scheduler sleeps it
 *   calls the physics model once; that model is SITL::Embed, which calls
 *   vtable->step() below. The returned timestamp becomes the firmware's
 *   clock, so the run is lockstep and deterministic by construction.
 *
 * Conventions (same as ArduPilot SITL):
 *   - Earth frame NED, body frame FRD, SI units, angles in radians.
 *   - accel_body is SPECIFIC FORCE (what an IMU measures): a vehicle
 *     sitting level on the ground reads (0, 0, -9.80665).
 *   - pos_ned_m is relative to the home location given to init().
 *
 * SPDX-License-Identifier: GPL-3.0-or-later  (it is linked into ArduPilot)
 */
#ifndef AP_EMBED_H
#define AP_EMBED_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define AP_EMBED_ABI_VERSION 1u
#define AP_EMBED_MAX_SERVOS 32
#define AP_EMBED_MAX_RANGEFINDERS 6
#define AP_EMBED_MAX_RPM 12

/* Firmware -> physics, once per physics frame. */
typedef struct {
    uint64_t firmware_time_us;          /* firmware clock at this call */
    uint16_t servos_pwm[AP_EMBED_MAX_SERVOS]; /* 0 = channel not output */
    float wind_speed_mps;               /* from SIM_WIND_* params */
    float wind_dir_deg;
    float wind_turbulence;
    float wind_dir_z_deg;
} ap_servo_frame_t;

/* Bits for ap_vehicle_state_t.valid_mask (optional fields). */
#define AP_EMBED_HAS_RANGEFINDER(i) (1u << (i))      /* bits 0..5  */
#define AP_EMBED_HAS_BATTERY        (1u << 8)
#define AP_EMBED_HAS_RPM            (1u << 9)
#define AP_EMBED_HAS_AIRSPEED       (1u << 10)
#define AP_EMBED_HAS_WIND           (1u << 11)

/* Physics -> firmware: ground-truth rigid-body state after the step.
 * ArduPilot's own sensor layer (SIM_IMU_*, SIM_GPS_*, SIM_BARO_* params)
 * still adds noise, bias, lag and dropouts on top of this. */
typedef struct {
    double timestamp_s;                 /* physics time, strictly increasing */
    double pos_ned_m[3];
    double vel_ned_mps[3];
    double quat_wxyz[4];                /* body -> NED rotation */
    double gyro_body_rps[3];
    double accel_body_mps2[3];          /* specific force, see header note */

    uint32_t valid_mask;
    float rangefinder_m[AP_EMBED_MAX_RANGEFINDERS];
    float battery_voltage_v;
    float battery_current_a;
    float rpm[AP_EMBED_MAX_RPM];
    float airspeed_mps;
    float wind_ned_mps[3];
} ap_vehicle_state_t;

typedef struct {
    uint32_t abi_version;               /* must be AP_EMBED_ABI_VERSION */
    void *user;                         /* passed back to every callback */

    /* Called once, on the firmware main thread, before the first step.
     * Return 0 on success. */
    int (*init)(void *user, double home_lat_deg, double home_lng_deg,
                float home_alt_m, float home_yaw_deg);

    /* Advance the physics by one frame. Return 0 on success; non-zero
     * stops the firmware (AP_HAL::panic). Must not call back into the
     * firmware. */
    int (*step)(void *user, const ap_servo_frame_t *in,
                ap_vehicle_state_t *out);

    /* Firmware is about to exit (or reboot). Optional, may be NULL. */
    void (*on_exit)(void *user, int code);
} ap_embed_vtable_t;

/* Register the physics host. Call before ap_main(). Returns 0 on success,
 * -1 on a NULL table or ABI mismatch. The table must outlive the firmware. */
int ap_embed_register(const ap_embed_vtable_t *vtable);

/* The firmware entry point (main() renamed via -DAP_MAIN=ap_main).
 * Runs the vehicle forever on the calling thread. Only one instance per
 * process: ArduPilot uses global singletons. */
int ap_main(int argc, char *const argv[]);

#ifdef __cplusplus
}
#endif

#endif /* AP_EMBED_H */
