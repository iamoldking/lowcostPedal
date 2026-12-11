// townace_can.cpp - see townace_can.h
#include "townace_can.h"

static TaGear decode_gear(const uint8_t *d) {
  if (d[0] & 0x01) return GEAR_P;
  if (d[1] & 0x80) return GEAR_R;
  if (d[1] & 0x40) return GEAR_N;
  if (d[1] & 0x20) return GEAR_D;
  if (d[1] & 0x10) return GEAR_2;
  if (d[1] & 0x08) return GEAR_L;
  return GEAR_NONE;                         // lever moving between positions
}

static bool is_drive(TaGear g) { return g == GEAR_D || g == GEAR_2 || g == GEAR_L; }

bool TownAceCan::feed(const CanFrame &f, uint32_t now) {
  if (f.id == 0x0A1 && f.dlc >= 7) {
    speed_x100     = ((uint16_t)f.data[4] << 8) | f.data[5];
    brake_can      = f.data[0] & 0x20;
    brake_pressure = f.data[6];
    t_0a1 = now ? now : 1;                  // 0 means "never"
    return true;
  }
  if (f.id == 0x20C && f.dlc >= 2) {
    gear = decode_gear(f.data);
    if (gear != GEAR_NONE) last_gear = gear;
    if (is_drive(gear)) t_drive_gear = now ? now : 1;
    t_20c = now ? now : 1;
    return true;
  }
  if (f.id == 0x384 && f.dlc >= 1) {
    handbrake = f.data[0] & 0x01;
    t_384 = now ? now : 1;
    return true;
  }
  return false;
}

bool TownAceCan::speedOk(uint32_t now, uint16_t timeout_ms) const {
  return t_0a1 != 0 && (uint32_t)(now - t_0a1) <= timeout_ms;
}

bool TownAceCan::driveGearOk(uint32_t now, uint16_t lost_ms) const {
  return t_drive_gear != 0 && (uint32_t)(now - t_drive_gear) <= lost_ms;
}
