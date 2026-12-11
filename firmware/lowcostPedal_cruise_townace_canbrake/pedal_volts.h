// pedal_volts.h - 0x5A6 PEDAL_VOLTS: pedal input and output volts (debug frame)
// Layout (Motorola, 12 bits, 2 mV per bit):
//   byte 0, 1 hi   ACC_IN_1   pedal sensor 1 (A0)
//   byte 1 lo, 2   ACC_IN_2   pedal sensor 2 (A1)
//   byte 3, 4 hi   ACC_OUT_1  output 1 to the PCM (commanded, from OUT1_TAB)
//   byte 4 lo, 5   ACC_OUT_2  output 2 to the PCM (commanded, from OUT2_TAB)
//   byte 6 bit 7   PCM5V_OK
//   byte 6 bit 6   PEDAL_DIFF_OK
//   byte 6 bit 5   OUT_FROM_CRUISE
//   byte 6 bit 4   reserved, 0
//   byte 6 bit 3-0 COUNTER
//   byte 7         CHECKSUM   Toyota: (bytes 0-6 + 0x05 + 0xA6 + 8) & 0xFF
// Example: IN 0.772 / 1.574 V, OUT the same, PCM 5V OK, counter 5 -> 18 23 13 18 23 13 85 D4
//
#pragma once
#include <stdint.h>

static const uint16_t PEDAL_VOLTS_ID = 0x5A6;

struct PedalVolts {
  uint16_t in1_mv, in2_mv, out1_mv, out2_mv;  // millivolts
  bool pcm5v_ok, diff_ok, from_cruise;
  uint8_t counter;                            // 0..15
};

// mV -> 12-bit raw, 2 mV per bit, rounded; 8190 mV and above = 4095 (sent as is, no N/A code)
static inline uint16_t pedal_volts_raw(uint16_t mv) {
  uint16_t r = (uint16_t)((mv + 1u) / 2u);
  return r > 4095 ? 4095 : r;
}

static inline uint8_t pedal_volts_checksum(const uint8_t *d) {
  uint16_t s = (uint8_t)(PEDAL_VOLTS_ID >> 8) + (uint8_t)(PEDAL_VOLTS_ID & 0xFF) + 8;
  for (uint8_t i = 0; i < 7; i++) s += d[i];
  return (uint8_t)s;
}

// d must hold 8 bytes
static inline void pedal_volts_build(uint8_t *d, const PedalVolts &v) {
  uint16_t a = pedal_volts_raw(v.in1_mv), b = pedal_volts_raw(v.in2_mv);
  uint16_t c = pedal_volts_raw(v.out1_mv), e = pedal_volts_raw(v.out2_mv);
  d[0] = (uint8_t)(a >> 4);
  d[1] = (uint8_t)(((a & 0x0F) << 4) | (b >> 8));
  d[2] = (uint8_t)(b & 0xFF);
  d[3] = (uint8_t)(c >> 4);
  d[4] = (uint8_t)(((c & 0x0F) << 4) | (e >> 8));
  d[5] = (uint8_t)(e & 0xFF);
  d[6] = (uint8_t)((v.pcm5v_ok ? 0x80 : 0) | (v.diff_ok ? 0x40 : 0) | (v.from_cruise ? 0x20 : 0) |
                   (v.counter & 0x0F));
  d[7] = pedal_volts_checksum(d);
}

// false = wrong length or bad checksum (v is not changed then)
static inline bool pedal_volts_parse(const uint8_t *d, uint8_t dlc, PedalVolts &v) {
  if (dlc != 8 || pedal_volts_checksum(d) != d[7]) return false;
  v.in1_mv  = (uint16_t)(((uint16_t)d[0] << 4) | (d[1] >> 4)) * 2u;
  v.in2_mv  = (uint16_t)(((uint16_t)(d[1] & 0x0F) << 8) | d[2]) * 2u;
  v.out1_mv = (uint16_t)(((uint16_t)d[3] << 4) | (d[4] >> 4)) * 2u;
  v.out2_mv = (uint16_t)(((uint16_t)(d[4] & 0x0F) << 8) | d[5]) * 2u;
  v.pcm5v_ok    = d[6] & 0x80;
  v.diff_ok     = d[6] & 0x40;
  v.from_cruise = d[6] & 0x20;
  v.counter     = d[6] & 0x0F;
  return true;
}
