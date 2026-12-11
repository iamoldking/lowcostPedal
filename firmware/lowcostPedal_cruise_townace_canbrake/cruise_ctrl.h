// cruise_ctrl.h - Town Ace cruise throttle while in state CRUISE. Pure logic, no pins.
//
// Sub-modes (2026-11-20):
//   CONTROL : PID holds the set speed. Output 1 = PID, rate limited (+0.5 % / -4 % per 100 ms),
//             between idle and the CRUISE_MAX_PCT limit.
//   OVERRIDE: driver pedal > output + CRUISE_HYST_PCT -> output = pedal (driver wins).
//   COAST   : driver let go (pedal <= the output before the override) -> output = pedal,
//             0 % when fully released. Waits until speed < set - RESUME_BELOW_KPH.
//   RECOVER : ramps +RATE_RECOVER_PCT per 100 ms from the driver's pedal (0 % if released)
//             back to the output before the override, then CONTROL.
// Driver authority (2026-11-20): while cruising the output is the driver's pedal whenever it
// counts and is higher than the cruise output. A pedal below idle + DRIVER_DEADBAND_PCT (12 %)
// does not count (foot resting) and is treated as released (0 %).
// Pedal and outputs are pedal-sensor-1 ADC counts (PCM 5V reference).
#pragma once
#include <Arduino.h>

class CruiseCtrl {
 public:
  enum Sub : uint8_t { CONTROL = 0, OVERRIDE = 1, COAST = 2, RECOVER = 3 };

  // Call when cruise starts (SET / RES). p_idle / p_floor = learned pedal range.
  void start(int16_t pedal, float speed_kph, int16_t p_idle, int16_t p_floor);

  // Every loop. Returns true if output 1 must be out1(); false = copy the pedal.
  bool loop(int16_t pedal, float speed_kph, uint16_t set_kph);

  // Every PID_PERIOD_MS (100 ms).
  void tick(uint16_t set_kph, float speed_kph);

  int16_t out1() const { return out_; }
  Sub     sub() const { return sub_; }
  bool    driverActive() const { return sub_ == OVERRIDE || sub_ == COAST; } // LED slow blink, 0x1A6 = 3
  int16_t limitMax() const { return max_; }
  int16_t idle() const { return min_; }
  // pedal as the cruise logic sees it: below idle + 12 % -> idle (foot resting, not counted)
  int16_t effPedal(int16_t pedal) const { return pedal >= min_ + dead_ ? pedal : min_; }

 private:
  // PID, proportional on measurement (no jump at start): out += KI*err - KP*d(speed)
  float sum_ = 0, last_in_ = 0;
  int16_t out_ = 0, pre_ = 0;          // output now / output before the override
  int16_t min_ = 0, max_ = 1023;       // idle / CRUISE_MAX_PCT limit
  int16_t up_ = 3, down_ = 23, recover_ = 17, hyst_ = 17, dead_ = 70;
  Sub sub_ = CONTROL;
  int16_t clampOut(int32_t v) const { return v < min_ ? min_ : (v > max_ ? max_ : (int16_t)v); }
};
