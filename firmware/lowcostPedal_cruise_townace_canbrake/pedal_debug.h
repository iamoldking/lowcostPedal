// pedal_debug.h - 0x5A7 PEDAL_DEBUG: what the board is doing (also read by the HUD)
// Layout (Motorola):
//   byte 0 bit 7-4  STATE         0 OFF, 1 READY, 2 CRUISE, 4 FAULT
//   byte 0 bit 3-0  CTRL_SUB      0 CONTROL, 1 OVERRIDE, 2 COAST, 3 RECOVER, 15 not cruising
//   byte 1          REASON        last cancel / refuse / fault reason (codes below)
//   byte 2 bit 7..0 RELAY_ON, BRAKE, GEAR_OK, SPEED_OK, HANDBRAKE, DRIVER_ACTIVE, OUT2_AT_MAX, OUT_AT_FLOOR
//                   (the last two: happened since the previous frame)
//   byte 3 bit 7-4  RESET_CAUSE   bit 3 watchdog (the WDT interrupt fired before this start),
//                                 2 brown-out, 1 external, 0 power-on
//                                 (bits 2..0 only if a bootloader left MCUSR); 0 = unknown
//   byte 3 bit 3-0  BOOT_COUNT    EEPROM boot counter, low 4 bits
//   byte 4          LOOP_MAX_MS   longest completed loop() since the previous frame; 255 = 255 ms or more,
//                                 or a watchdog stage-1 timeout (~125 ms) the loop recovered from
//   byte 5          SPEED_KPH
//   byte 6 bit 7-4  EVENT_SEQ     +1 when the end-of-loop STATE, CTRL_SUB or REASON differs from the last loop
//   byte 6 bit 3-0  COUNTER
//   byte 7          CHECKSUM      Toyota: (bytes 0-6 + 0x05 + 0xA7 + 8) & 0xFF
//
#pragma once
#include <stdint.h>
#include <string.h>

static const uint16_t PEDAL_DEBUG_ID = 0x5A7;
static const uint8_t  DBG_SUB_NONE = 15;

// flags, byte 2
enum : uint8_t {
  DBG_RELAY_ON = 0x80, DBG_BRAKE = 0x40, DBG_GEAR_OK = 0x20, DBG_SPEED_OK = 0x10,
  DBG_HANDBRAKE = 0x08, DBG_DRIVER_ACTIVE = 0x04, DBG_OUT2_AT_MAX = 0x02, DBG_OUT_AT_FLOOR = 0x01,
};
// RESET_CAUSE bits = MCUSR bits
enum : uint8_t { DBG_RST_POWER = 0x01, DBG_RST_EXT = 0x02, DBG_RST_BROWNOUT = 0x04, DBG_RST_WATCHDOG = 0x08 };

struct PedalDebug {
  uint8_t state, sub, reason, flags, reset_cause, boot_count, loop_max_ms, speed_kph, event_seq, counter;
};

// REASON codes. text = the firmware's g_cancel_reason string; short_name = 8 chars max for the LCD.
// The UNO only needs short_name: it defines PEDAL_DEBUG_REASON_TEXT 0 before including this file,
// which keeps ~170 bytes of strings out of its 2 KB RAM.
#ifndef PEDAL_DEBUG_REASON_TEXT
#define PEDAL_DEBUG_REASON_TEXT 1
#endif
#if PEDAL_DEBUG_REASON_TEXT
#define DBG_TEXT(s) s
#else
#define DBG_TEXT(s) ""
#endif
struct DbgReason { uint8_t code; const char *text; const char *short_name; };
static const DbgReason kDbgReasons[] = {
  {0, DBG_TEXT(""), "-"},
  {1, DBG_TEXT("brake"), "brake"},
  {2, DBG_TEXT("gear not D/2/L"), "gear"},
  {3, DBG_TEXT("handbrake"), "handbrk"},
  {4, DBG_TEXT("below cancel speed"), "<15kmh"},
  {5, DBG_TEXT("cancel"), "cancel"},
  {6, DBG_TEXT("on/off"), "on/off"},
  {7, DBG_TEXT("master off"), "mstr off"},
  {8, DBG_TEXT("speed range"), "spd rng"},
  {9, DBG_TEXT("pedal2 offset"), "p2 offs"},
  {10, DBG_TEXT("no last speed"), "no last"},
  {11, DBG_TEXT("fault cleared"), "flt clr"},
  {20, DBG_TEXT("can 0x0A1 timeout"), "to 0A1"},
  {21, DBG_TEXT("can 0x20C timeout"), "to 20C"},
  {22, DBG_TEXT("can 0x384 timeout"), "to 384"},
  {23, DBG_TEXT("pcm 5v low"), "pcm5v lo"},
  {24, DBG_TEXT("pedal sensors"), "ped sens"},
  {25, DBG_TEXT("can init"), "can init"},
};
static const uint8_t DBG_REASON_OTHER = 255;

static inline uint8_t pedal_debug_reason_code(const char *text) {
  if (!text) return 0;
  for (uint8_t i = 0; i < sizeof(kDbgReasons) / sizeof(kDbgReasons[0]); i++)
    if (strcmp(text, kDbgReasons[i].text) == 0) return kDbgReasons[i].code;
  return DBG_REASON_OTHER;
}

static inline const char *pedal_debug_reason_short(uint8_t code) {
  for (uint8_t i = 0; i < sizeof(kDbgReasons) / sizeof(kDbgReasons[0]); i++)
    if (kDbgReasons[i].code == code) return kDbgReasons[i].short_name;
  return "other";
}

static inline uint8_t pedal_debug_checksum(const uint8_t *d) {
  uint16_t s = (uint8_t)(PEDAL_DEBUG_ID >> 8) + (uint8_t)(PEDAL_DEBUG_ID & 0xFF) + 8;
  for (uint8_t i = 0; i < 7; i++) s += d[i];
  return (uint8_t)s;
}

// d must hold 8 bytes
static inline void pedal_debug_build(uint8_t *d, const PedalDebug &v) {
  d[0] = (uint8_t)((v.state & 0x0F) << 4 | (v.sub & 0x0F));
  d[1] = v.reason;
  d[2] = v.flags;
  d[3] = (uint8_t)((v.reset_cause & 0x0F) << 4 | (v.boot_count & 0x0F));
  d[4] = v.loop_max_ms;
  d[5] = v.speed_kph;
  d[6] = (uint8_t)((v.event_seq & 0x0F) << 4 | (v.counter & 0x0F));
  d[7] = pedal_debug_checksum(d);
}

// false = wrong length or bad checksum (v is not changed then)
static inline bool pedal_debug_parse(const uint8_t *d, uint8_t dlc, PedalDebug &v) {
  if (dlc != 8 || pedal_debug_checksum(d) != d[7]) return false;
  v.state = d[0] >> 4;
  v.sub = d[0] & 0x0F;
  v.reason = d[1];
  v.flags = d[2];
  v.reset_cause = d[3] >> 4;
  v.boot_count = d[3] & 0x0F;
  v.loop_max_ms = d[4];
  v.speed_kph = d[5];
  v.event_seq = d[6] >> 4;
  v.counter = d[6] & 0x0F;
  return true;
}
