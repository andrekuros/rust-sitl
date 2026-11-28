/*
  SITL physics backend that delegates to an in-process host via the
  ap_embed C ABI (see ap_embed.h). Select with --model embed.

  SPDX-License-Identifier: GPL-3.0-or-later
*/
#pragma once

#include "SIM_config.h"

#if AP_SIM_EMBED_ENABLED

#include "SIM_Aircraft.h"
#include "ap_embed.h"

// HAL hook: report shutdown (0) or reboot request (-1) to the host
void ap_embed_notify_exit(int code);
bool ap_embed_host_registered(void);

namespace SITL {

class Embed : public Aircraft {
public:
    Embed(const char *frame_str);

    void update(const struct sitl_input &input) override;

    bool height_agl_override(float &height_m) const override {
        height_m = host_height_agl;
        return have_height_agl;
    }

    static Aircraft *create(const char *frame_str) {
        return NEW_NOTHROW Embed(frame_str);
    }

private:
    void copy_state(const ap_vehicle_state_t &s);

    bool host_initialised;
    double first_timestamp_s;
    uint64_t base_time_us;
    double last_timestamp_s = -1;
    double prev_timestamp_s = -1;
    bool have_height_agl;
    float host_height_agl;
};

}  // namespace SITL

#endif  // AP_SIM_EMBED_ENABLED
