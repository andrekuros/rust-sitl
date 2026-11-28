/*
  SITL::EmbedSerial — hardware-in-the-loop transport for the ap_embed ABI.

  The flight controller runs the real flight code with simulated sensors
  (Simulation-on-Hardware), and the vehicle physics runs on a PC: every
  physics frame, the servo outputs go out over a serial port (USB CDC or
  UART) and the PC answers with the vehicle state. Same structs as
  SIM_Embed (ap_embed.h), framed with a header and CRC.

  SITL (to test without hardware):  --model embed-serial:5 --serial5 tcp:5765
  Hardware (hwdef.dat, with SimOnHW.inc):
      define AP_SIM_EMBED_SERIAL_ENABLED 1
      define AP_SIM_FRAME_CLASS EmbedSerial
      define AP_SIM_FRAME_STRING "embed-serial:1"     # SERIAL1

  Wire format (little-endian):
      0xA5 0x5A  type:u8  seq:u8  len:u16  payload[len]  crc16(x25 over type..payload)
      type 1 = ap_servo_frame_t (FC -> PC), 2 = ap_vehicle_state_t (PC -> FC)

  SPDX-License-Identifier: GPL-3.0-or-later
*/
#pragma once

#include "SIM_config.h"

#if AP_SIM_EMBED_SERIAL_ENABLED

#include "SIM_Embed.h"
#include <AP_HAL/AP_HAL.h>

namespace SITL {

class EmbedSerial : public Embed {
public:
    EmbedSerial(const char *frame_str);

    static Aircraft *create(const char *frame_str) {
        return NEW_NOTHROW EmbedSerial(frame_str);
    }

    // transport, used by the vtable trampolines
    int exchange(const ap_servo_frame_t &in, ap_vehicle_state_t &out);

    uint32_t timeouts;
    uint32_t crc_errors;
    uint32_t consecutive_timeouts;

private:
    AP_HAL::UARTDriver *uart;
    uint8_t port;
    uint8_t seq;
    bool started;
    ap_vehicle_state_t last_state {};
    bool have_state;

    // receive parser
    uint8_t rx[sizeof(ap_vehicle_state_t) + 8];
    uint16_t rx_len;

    void send_frame(uint8_t type, const void *payload, uint16_t len);
    bool poll_reply(ap_vehicle_state_t &out);
    void service_uart();
};

}  // namespace SITL

#endif  // AP_SIM_EMBED_SERIAL_ENABLED
