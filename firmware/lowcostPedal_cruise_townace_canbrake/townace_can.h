// townace_can.h - Toyota Town Ace CAN signals used by the cruise firmware (receive only)
// Positions verified on the car 2026-11-17/19:
//   0x0A1 BRAKE        bytes 4-5 speed x 0.01 km/h; byte 0 bit 5 brake pedal; byte 6 pressure raw
//   0x20C TRANSMISSION P = byte 0 bit 0; byte 1: R 0x80, N 0x40, D 0x20, 2 0x10, L 0x08
//                      (all gear bits are 0 for ~0.1 s while the lever moves)
//   0x384 HANDBRAKE    byte 0 bit 0, 1 = pulled
// Time is board_ms(): this file does not use millis().
#pragma once
#include <Arduino.h>
#include "mcp2515_min.h"

enum TaGear : char {
  GEAR_NONE = '-',   // never received / lever between positions
  GEAR_P = 'P', GEAR_R = 'R', GEAR_N = 'N', GEAR_D = 'D', GEAR_2 = '2', GEAR_L = 'L',
};

struct TownAceCan {
  // last decoded values
  uint16_t speed_x100 = 0;     // km/h x 100 (0x0A1)
  bool     brake_can  = false; // 0x0A1 brake bit; cancels cruise when BRAKE_SOURCE is 1 or 2 (config.h)
  uint8_t  brake_pressure = 0; // 0x0A1 byte 6 raw, 0..255 (saturates)
  TaGear   gear       = GEAR_NONE; // lever right now (GEAR_NONE in the shift gap)
  TaGear   last_gear  = GEAR_NONE; // last real position (kept through the shift gap)
  bool     handbrake  = false; // 0x384

  // board_ms() of the last frame of each ID; 0 = never
  uint32_t t_0a1 = 0, t_20c = 0, t_384 = 0;
  // board_ms() when D/2/L was last seen
  uint32_t t_drive_gear = 0;

  // Give every received frame to this. Returns true if the ID was one of ours.
  bool feed(const CanFrame &f, uint32_t now);

  // speed (km/h) is valid: 0x0A1 received within timeout_ms
  bool speedOk(uint32_t now, uint16_t timeout_ms) const;
  float speedKph() const { return speed_x100 * 0.01f; }

  // lever has been D, 2 or L within lost_ms (covers the ~0.1 s shift gap)
  bool driveGearOk(uint32_t now, uint16_t lost_ms) const;
};
