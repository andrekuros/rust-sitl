/*
  SITL::Embed — in-process physics host for ArduPilot SITL.

  Modelled on SIM_JSON.cpp, minus the UDP socket and the JSON parser:
  update() is called from SITL_State::_fdm_input_local() every time the
  firmware's scheduler sleeps, and we call straight into the host.

  SPDX-License-Identifier: GPL-3.0-or-later
*/
#include "SIM_Embed.h"

#if AP_SIM_EMBED_ENABLED

#include <AP_HAL/AP_HAL.h>
#include <AP_Math/AP_Math.h>
#include <string.h>

using namespace SITL;

static const ap_embed_vtable_t *g_host;
// true when the host lives in this process (it called the public
// ap_embed_register): then exit/reboot must not kill or exec() it
static bool g_host_in_process;

static bool vtable_ok(const ap_embed_vtable_t *vtable)
{
    return vtable != nullptr && vtable->abi_version == AP_EMBED_ABI_VERSION &&
           vtable->step != nullptr;
}

extern "C" int ap_embed_register(const ap_embed_vtable_t *vtable)
{
    if (!vtable_ok(vtable)) {
        return -1;
    }
    g_host = vtable;
    g_host_in_process = true;
    return 0;
}

// for transports inside the firmware (e.g. EmbedSerial): the physics is
// elsewhere, so the firmware keeps its normal exit/reboot behaviour
int ap_embed_set_transport(const ap_embed_vtable_t *vtable)
{
    if (!vtable_ok(vtable)) {
        return -1;
    }
    g_host = vtable;
    g_host_in_process = false;
    return 0;
}

// called by HAL_SITL on shutdown (code 0) or reboot request (code -1)
void ap_embed_notify_exit(int code)
{
    if (g_host != nullptr && g_host->on_exit != nullptr) {
        g_host->on_exit(g_host->user, code);
    }
}

bool ap_embed_host_registered(void)
{
    return g_host != nullptr && g_host_in_process;
}

Embed::Embed(const char *frame_str) :
    Aircraft(frame_str)
{
    // the host owns time: never let SITL free-run ahead of the physics
    use_time_sync = true;
}

void Embed::update(const struct sitl_input &input)
{
    if (g_host == nullptr) {
        AP_HAL::panic("embed: no physics host registered (call ap_embed_register before ap_main)");
    }

    if (!host_initialised) {
        if (g_host->init != nullptr &&
            g_host->init(g_host->user,
                         home.lat * 1.0e-7, home.lng * 1.0e-7,
                         home.alt * 0.01f, home_yaw) != 0) {
            AP_HAL::panic("embed: host init failed");
        }
        host_initialised = true;
        base_time_us = time_now_us;
    }

    ap_servo_frame_t in {};
    in.firmware_time_us = time_now_us;
    static_assert(ARRAY_SIZE(input.servos) <= AP_EMBED_MAX_SERVOS, "servo count");
    memcpy(in.servos_pwm, input.servos, sizeof(input.servos));
    in.wind_speed_mps  = input.wind.speed;
    in.wind_dir_deg    = input.wind.direction;
    in.wind_turbulence = input.wind.turbulence;
    in.wind_dir_z_deg  = input.wind.dir_z;

    ap_vehicle_state_t out {};
    if (g_host->step(g_host->user, &in, &out) != 0) {
        AP_HAL::panic("embed: host step failed");
    }

    copy_state(out);

    // firmware clock follows physics time exactly (lockstep)
    if (last_timestamp_s < 0) {
        first_timestamp_s = out.timestamp_s;
    } else if (!(out.timestamp_s > last_timestamp_s)) {
        AP_HAL::panic("embed: physics time must strictly increase");
    }
    last_timestamp_s = out.timestamp_s;
    time_now_us = base_time_us +
        uint64_t(llround((out.timestamp_s - first_timestamp_s) * 1.0e6));
    // first frame: advance by one nominal frame so the clock moves
    if (time_now_us == base_time_us) {
        time_now_us += frame_time_us;
    }

    // match SITL's notion of frame rate to the host's step, then let SITL
    // pace wall-clock time to SIM_SPEEDUP (time is already advanced, so
    // time_advance() only sleeps; a huge SIM_SPEEDUP = run flat out)
    const double dt = out.timestamp_s - prev_timestamp_s;
    if (prev_timestamp_s >= 0 && dt > 0 && dt < 0.1) {
        adjust_frame_time(1.0 / dt);
    }
    prev_timestamp_s = out.timestamp_s;
    time_advance();

    update_mag_field_bf();
}

void Embed::copy_state(const ap_vehicle_state_t &s)
{
    gyro       = Vector3f(s.gyro_body_rps[0], s.gyro_body_rps[1], s.gyro_body_rps[2]);
    accel_body = Vector3f(s.accel_body_mps2[0], s.accel_body_mps2[1], s.accel_body_mps2[2]);
    velocity_ef = Vector3f(s.vel_ned_mps[0], s.vel_ned_mps[1], s.vel_ned_mps[2]);

    // host position is relative to home; SITL keeps it relative to origin
    position = Vector3d(s.pos_ned_m[0], s.pos_ned_m[1], s.pos_ned_m[2]);
    position.xy() += origin.get_distance_NE_double(home);

    Quaternion q(s.quat_wxyz[0], s.quat_wxyz[1], s.quat_wxyz[2], s.quat_wxyz[3]);
    q.normalize();
    q.rotation_matrix(dcm);

    if (s.valid_mask & AP_EMBED_HAS_WIND) {
        wind_ef = Vector3f(s.wind_ned_mps[0], s.wind_ned_mps[1], s.wind_ned_mps[2]);
    }
    if (s.valid_mask & AP_EMBED_HAS_AIRSPEED) {
        airspeed = s.airspeed_mps;
        airspeed_pitot = s.airspeed_mps;
    } else {
        velocity_air_ef = velocity_ef - wind_ef;
        velocity_air_bf = dcm.transposed() * velocity_air_ef;
        update_eas_airspeed();
    }

    for (uint8_t i = 0; i < AP_EMBED_MAX_RANGEFINDERS && i < ARRAY_SIZE(rangefinder_m); i++) {
        if (s.valid_mask & AP_EMBED_HAS_RANGEFINDER(i)) {
            rangefinder_m[i] = s.rangefinder_m[i];
        }
    }
    if (s.valid_mask & AP_EMBED_HAS_BATTERY) {
        battery_voltage = s.battery_voltage_v;
        battery_current = s.battery_current_a;
    }
    if (s.valid_mask & AP_EMBED_HAS_RC) {
        // same scaling as SIM_JSON / AP_RCProtocol_FDM: 0..1 for 1000..2000us
        rcin_chan_count = 0;
        for (uint8_t i = 0; i < AP_EMBED_MAX_RC && i < ARRAY_SIZE(rcin); i++) {
            if (s.rc_pwm[i] == 0) {
                break;
            }
            rcin[i] = (s.rc_pwm[i] - 1000.0f) * 0.001f;
            rcin_chan_count = i + 1;
        }
    }
    have_height_agl = (s.valid_mask & AP_EMBED_HAS_HEIGHT_AGL) != 0;
    host_height_agl = s.height_agl_m;
    if (s.valid_mask & AP_EMBED_HAS_RPM) {
        motor_mask = 0;
        for (uint8_t i = 0; i < AP_EMBED_MAX_RPM; i++) {
            rpm[i] = s.rpm[i];
            motor_mask |= (1U << i);
        }
    }

    // lat/lng/alt from the NED position
    update_position();
}

#endif  // AP_SIM_EMBED_ENABLED
