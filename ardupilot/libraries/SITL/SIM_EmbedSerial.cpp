/*
  SITL::EmbedSerial — see SIM_EmbedSerial.h.

  SPDX-License-Identifier: GPL-3.0-or-later
*/
#include "SIM_EmbedSerial.h"

#if AP_SIM_EMBED_SERIAL_ENABLED

#include <stdlib.h>
#include <string.h>

#if CONFIG_HAL_BOARD == HAL_BOARD_SITL
#include <unistd.h>
#endif

extern const AP_HAL::HAL& hal;

using namespace SITL;

static constexpr uint8_t MAGIC0 = 0xA5;
static constexpr uint8_t MAGIC1 = 0x5A;
static constexpr uint8_t TYPE_SERVO = 1;
static constexpr uint8_t TYPE_STATE = 2;
static constexpr uint32_t REPLY_TIMEOUT_US = 200000;

// CRC-16/MCRF4XX, as MAVLink's "x25" (same routine as the Rust side)
static uint16_t crc_x25(const uint8_t *buf, uint32_t len, uint16_t crc)
{
    for (uint32_t i = 0; i < len; i++) {
        uint8_t tmp = buf[i] ^ (uint8_t)(crc & 0xFF);
        tmp ^= (tmp << 4);
        crc = (crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4);
    }
    return crc;
}

static int serial_step(void *user, const ap_servo_frame_t *in, ap_vehicle_state_t *out)
{
    return ((EmbedSerial *)user)->exchange(*in, *out);
}

EmbedSerial::EmbedSerial(const char *frame_str) :
    Embed(frame_str)
{
    // frame string "embed-serial:N" selects SERIALn
    const char *colon = strchr(frame_str, ':');
    port = colon ? (uint8_t)atoi(colon + 1) : 1;

    static ap_embed_vtable_t vt;
    vt.abi_version = AP_EMBED_ABI_VERSION;
    vt.user = this;
    vt.init = nullptr;
    vt.step = serial_step;
    vt.on_exit = nullptr;
    ap_embed_set_transport(&vt);
}

void EmbedSerial::send_frame(uint8_t type, const void *payload, uint16_t len)
{
    uint8_t hdr[6] { MAGIC0, MAGIC1, type, seq, uint8_t(len & 0xFF), uint8_t(len >> 8) };
    uint16_t crc = crc_x25(&hdr[2], 4, 0xFFFF);
    crc = crc_x25((const uint8_t *)payload, len, crc);
    const uint8_t tail[2] { uint8_t(crc & 0xFF), uint8_t(crc >> 8) };
    uart->write(hdr, sizeof(hdr));
    uart->write((const uint8_t *)payload, len);
    uart->write(tail, sizeof(tail));
}

void EmbedSerial::service_uart()
{
#if CONFIG_HAL_BOARD == HAL_BOARD_SITL
    // SITL UARTs are serviced from the IO "thread", which doesn't run while
    // the physics step is in progress: pump the socket ourselves
    uart->_timer_tick();
#endif
}

bool EmbedSerial::poll_reply(ap_vehicle_state_t &out)
{
    const uint16_t want = 6 + sizeof(ap_vehicle_state_t) + 2;
    while (uart->available() > 0) {
        uint8_t b;
        if (uart->read(&b, 1) != 1) {
            break;
        }
        if (rx_len == 0 && b != MAGIC0) {
            continue;
        }
        if (rx_len == 1 && b != MAGIC1) {
            rx_len = (b == MAGIC0) ? 1 : 0;
            continue;
        }
        if (rx_len < sizeof(rx)) {
            rx[rx_len++] = b;
        }
        if (rx_len == 6) {
            const uint16_t len = rx[4] | (rx[5] << 8);
            if (rx[2] != TYPE_STATE || len != sizeof(ap_vehicle_state_t)) {
                rx_len = 0;  // not for us / wrong ABI: resync
            }
        }
        if (rx_len == want) {
            rx_len = 0;
            uint16_t crc = crc_x25(&rx[2], 4 + sizeof(ap_vehicle_state_t), 0xFFFF);
            const uint16_t got = rx[want - 2] | (rx[want - 1] << 8);
            if (crc != got) {
                crc_errors++;
                continue;
            }
            if (rx[3] != seq) {
                continue;  // stale reply to an earlier frame
            }
            memcpy(&out, &rx[6], sizeof(out));
            return true;
        }
    }
    return false;
}

int EmbedSerial::exchange(const ap_servo_frame_t &in, ap_vehicle_state_t &out)
{
    if (uart == nullptr) {
        uart = hal.serial(port);
        if (uart == nullptr) {
            return -1;
        }
    }
    if (!started) {
        uart->begin(2000000, 1024, 4096);
        started = true;
    }

    seq++;
    send_frame(TYPE_SERVO, &in, sizeof(in));
    service_uart();

#if CONFIG_HAL_BOARD == HAL_BOARD_SITL
    // SITL's clock is stopped while the physics steps: count wall time.
    // Until the PC has answered once, wait indefinitely (boot before bridge).
    for (uint32_t waited_us = 0; !have_state || waited_us < REPLY_TIMEOUT_US; waited_us += 20) {
        if (!have_state && waited_us > 0 && waited_us % 2000000 == 0) {
            ::printf("embed-serial: waiting for physics on SERIAL%u\n", port);
            seq++;
            send_frame(TYPE_SERVO, &in, sizeof(in));  // re-announce
        }
        service_uart();
        if (poll_reply(out)) {
            last_state = out;
            have_state = true;
            consecutive_timeouts = 0;
            return 0;
        }
        usleep(20);
    }
#else
    uint32_t t0 = AP_HAL::micros();
    while (!have_state || AP_HAL::micros() - t0 < REPLY_TIMEOUT_US) {
        if (!have_state && AP_HAL::micros() - t0 > 1000000) {
            t0 = AP_HAL::micros();
            seq++;
            send_frame(TYPE_SERVO, &in, sizeof(in));  // re-announce until the PC answers
        }
        if (poll_reply(out)) {
            last_state = out;
            have_state = true;
            return 0;
        }
        hal.scheduler->delay_microseconds(50);
    }
#endif

    // no answer: hold the last state (advancing its clock) so the firmware
    // keeps running; the counter is visible for diagnostics
    timeouts++;
#if CONFIG_HAL_BOARD == HAL_BOARD_SITL
    // in SITL a vanished host would otherwise leave the firmware crawling
    // at one frame per timeout: fail loudly instead
    if (++consecutive_timeouts > 25) {
        AP_HAL::panic("embed-serial: physics host on SERIAL%u stopped answering", port);
    }
#endif
    if (!have_state) {
        return -1;
    }
    last_state.timestamp_s += 1.0 / get_rate_hz();
    out = last_state;
    return 0;
}

#endif  // AP_SIM_EMBED_SERIAL_ENABLED
