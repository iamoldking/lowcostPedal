// cruise_checks.cpp - see cruise_checks.h
#include "cruise_checks.h"
#include "config.h"

const char *CruiseChecks::faultReason(const CruiseInputs &in, uint32_t now) {
  if (!started_) { started_ = true; t_pcm_ok_ = now; t_pedal_ok_ = now; }

  if (!in.speed_ok)    return "can 0x0A1 timeout";
  if (!in.gear_msg_ok) return "can 0x20C timeout";
  if (!in.hb_msg_ok)   return "can 0x384 timeout";

  // PCM 5V on A2 (same as AREF): low = J3-1 missing or PCM supply problem
  if (in.pcm5v_adc >= PCM5V_MIN_ADC) t_pcm_ok_ = now;
  else if ((uint32_t)(now - t_pcm_ok_) >= FAULT_DEBOUNCE_MS) return "pcm 5v low";

  // pedal sensors: both present and p2 - p1 near 0.79 V
  int16_t diff = in.p2 - in.p1;
  bool pedal_ok = in.p1 > P1_IGNORE_BELOW && in.p2 > P1_IGNORE_BELOW &&
                  diff >= PEDAL_DIFF_ADC - PEDAL_DIFF_TOL_ADC &&
                  diff <= PEDAL_DIFF_ADC + PEDAL_DIFF_TOL_ADC;
  if (pedal_ok) t_pedal_ok_ = now;
  else if ((uint32_t)(now - t_pedal_ok_) >= FAULT_DEBOUNCE_MS) return "pedal sensors";

  return nullptr;
}

const char *CruiseChecks::readyReason(const CruiseInputs &in, bool cruising) {
  if (in.brake)          return "brake";
  if (!in.drive_gear_ok) return "gear not D/2/L";
  if (in.handbrake)      return "handbrake";
  if (cruising && in.speed_kph < CRUISE_CANCEL_KPH) return "below cancel speed";
  return nullptr;
}
