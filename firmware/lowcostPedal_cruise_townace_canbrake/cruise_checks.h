// cruise_checks.h - Town Ace cruise cancel / fault rules (2026-11-20). Pure logic, no pins.
//
// Two kinds of problems:
//  - driver / car condition -> back to READY (cruise can be set again later):
//      brake wire on, lever not D/2/L, handbrake pulled, speed below CRUISE_CANCEL_KPH (while cruising)
//  - board / signal problem -> FAULT (READY LED fast blink, ON/OFF clears it):
//      0x0A1 missing 100 ms, 0x20C or 0x384 missing 1 s, PCM 5V low, pedal sensors not plausible
#pragma once
#include <Arduino.h>

struct CruiseInputs {
  bool     brake;          // brake used to cancel (BRAKE_SOURCE in config.h: CAN 0x0A1 bit by default)
  bool     drive_gear_ok;  // D / 2 / L within the shift-gap time
  bool     handbrake;      // 0x384
  bool     speed_ok;       // 0x0A1 fresh (100 ms)
  uint16_t speed_kph;      // 0x0A1, rounded
  bool     gear_msg_ok;    // 0x20C fresh (1 s)
  bool     hb_msg_ok;      // 0x384 fresh (1 s)
  int16_t  p1, p2;         // pedal ADC
  uint16_t pcm5v_adc;      // A2
};

class CruiseChecks {
 public:
  // Board / signal problems. Returns a reason, or nullptr if all OK.
  // PCM 5V and pedal problems must last FAULT_DEBOUNCE_MS; CAN timeouts are already timed.
  const char *faultReason(const CruiseInputs &in, uint32_t now);

  // Driver / car conditions that end or forbid cruise. Returns a reason, or nullptr.
  // cruising = true adds "below cancel speed" (SET checks CRUISE_SET_MIN/MAX_KPH itself).
  static const char *readyReason(const CruiseInputs &in, bool cruising);

 private:
  uint32_t t_pcm_ok_ = 0, t_pedal_ok_ = 0;  // last time the value was good
  bool started_ = false;
};
