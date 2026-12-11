// scm_buttons.h - build the 0x1A6 SCM_BUTTONS frame that lowcostPedal sends
// Layout:
//   byte 0 bit 7-5  CRUISE_BUTTONS  0 NONE, 1 MAIN, 2 CANCEL, 3 SET_MINUS, 4 RES_PLUS (Honda CR-V 2016)
//   byte 1          CRUISE_STATE    0 OFF, 1 READY, 2 CRUISE, 3 OVERRIDE, 4 FAULT
//   byte 2          SET_SPEED       km/h, 0 = never set
//   byte 5 bit 7    MAIN_ON         1 = READY / CRUISE / OVERRIDE
//   byte 6 bit 3-0  COUNTER         0..15, +1 every frame
//   byte 7          CHECKSUM        Toyota: (bytes 0-6 + 0x01 + 0xA6 + 8) & 0xFF
// Example: CRUISE, SET held, 80 km/h, counter 5 -> 60 02 50 00 00 80 05 E6
#pragma once
#include <stdint.h>

static const uint16_t SCM_BUTTONS_ID = 0x1A6;

// Honda button codes
enum : uint8_t { SCM_BTN_NONE = 0, SCM_BTN_MAIN = 1, SCM_BTN_CANCEL = 2, SCM_BTN_SET = 3, SCM_BTN_RES = 4 };

// Toyota frame checksum: sum of data bytes 0..len-2 + ID high + ID low + length
static inline uint8_t toyota_checksum(uint16_t id, const uint8_t *d, uint8_t len) {
  uint16_t s = (uint8_t)(id >> 8) + (uint8_t)(id & 0xFF) + len;
  for (uint8_t i = 0; i + 1 < len; i++) s += d[i];
  return (uint8_t)s;
}

// d must hold 8 bytes
static inline void scm_buttons_build(uint8_t *d, uint8_t button, uint8_t state,
                                     uint8_t set_kph, bool main_on, uint8_t counter) {
  for (uint8_t i = 0; i < 8; i++) d[i] = 0;
  d[0] = (uint8_t)((button & 0x07) << 5);
  d[1] = state;
  d[2] = set_kph;
  d[5] = main_on ? 0x80 : 0x00;
  d[6] = counter & 0x0F;
  d[7] = toyota_checksum(SCM_BUTTONS_ID, d, 8);
}
