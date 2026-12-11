// cruise_ctrl.cpp - see cruise_ctrl.h
#include "cruise_ctrl.h"
#include "config.h"

static int16_t pct_of(int16_t range, int16_t pct) {   // rounded, at least 1 count
  int32_t v = ((int32_t)range * pct + 50) / 100;
  return v < 1 ? 1 : (int16_t)v;
}

static int16_t permil_of(int16_t range, int16_t permil) {   // 0.1 % steps, rounded, at least 1 count
  int32_t v = ((int32_t)range * permil + 500) / 1000;
  return v < 1 ? 1 : (int16_t)v;
}

void CruiseCtrl::start(int16_t pedal, float speed_kph, int16_t p_idle, int16_t p_floor) {
  int16_t range = p_floor - p_idle;
  min_ = p_idle;
  max_ = p_idle + (int16_t)(((int32_t)range * CRUISE_MAX_PCT) / 100);
  up_      = permil_of(range, RATE_UP_PERMIL);
  down_    = pct_of(range, RATE_DOWN_PCT);
  recover_ = pct_of(range, RATE_RECOVER_PCT);
  hyst_    = pct_of(range, CRUISE_HYST_PCT);
  dead_    = pct_of(range, DRIVER_DEADBAND_PCT);
  out_ = clampOut(pedal);              // start where the driver is, within the limit
  pre_ = out_;
  sum_ = out_;
  last_in_ = speed_kph;
  sub_ = CONTROL;
}

bool CruiseCtrl::loop(int16_t pedal_raw, float speed_kph, uint16_t set_kph) {
  int16_t pedal = effPedal(pedal_raw);   // below 12 % = released
  switch (sub_) {
    case CONTROL:
    case RECOVER:
      if (pedal > out_ + hyst_) {      // driver presses more than cruise + 3 %
        if (sub_ == CONTROL) pre_ = out_;  // remember the cruise output (RECOVER keeps the old one)
        sub_ = OVERRIDE;
        return false;
      }
      return true;
    case OVERRIDE:
      if (pedal <= pre_) sub_ = COAST;  // driver let go
      return false;                     // output = pedal either way
    case COAST:
      if (pedal > pre_ + hyst_) { sub_ = OVERRIDE; return false; }
      if (speed_kph < (float)set_kph - RESUME_BELOW_KPH) {
        sub_ = RECOVER;                 // ramp up in tick(), starting where the driver's foot is
        out_ = clampOut(pedal);         // never below the pedal: no drop, no override flip-flop
        return true;
      }
      return false;                     // coast: output = pedal (0 % when released)
  }
  return false;
}

void CruiseCtrl::tick(uint16_t set_kph, float speed_kph) {
  if (sub_ == RECOVER) {
    int16_t next = out_ + recover_;
    if (next >= pre_) {                 // back at the old cruise output -> PID again
      out_ = clampOut(pre_);
      sum_ = out_;
      last_in_ = speed_kph;
      sub_ = CONTROL;
    } else {
      out_ = clampOut(next);
    }
    return;
  }
  if (sub_ != CONTROL) { last_in_ = speed_kph; return; }   // PID paused

  float err = (float)set_kph - speed_kph;
  sum_ += PID_KI * err;
  sum_ -= PID_KP * (speed_kph - last_in_);
  last_in_ = speed_kph;
  if (sum_ < min_) sum_ = min_;                    // keep the fraction (small errors must add up)
  if (sum_ > max_) sum_ = max_;
  int16_t target = (int16_t)(sum_ + 0.5f);
  int16_t next = target;
  if (next > out_ + up_)   next = out_ + up_;      // +0.5 % per 100 ms (RATE_UP_PERMIL)
  if (next < out_ - down_) next = out_ - down_;    // -4 % per 100 ms
  out_ = clampOut(next);
  if (next != target) sum_ = out_;                  // anti-windup only when the rate limit cut it
}
