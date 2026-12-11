// pedal_limits.h - output limits and guarded learning of the pedal range. Pure logic (no Arduino
// calls), so it can be tested on a computer. Decisions: 2026-11-23.
//
// A1  Fixed safety floors, every state: output 1 >= OUT_FLOOR1_MV, output 2 >= OUT_FLOOR2_MV
//     (meter released pedal minus 40 mV; numbers in config.h; after PWM rounding the real output may be up to
//     OUT_FLOOR_PWM_TOL_MV = 10 mV under, 2026-11-23). One odd ADC sample can no longer
//     lower them. The learned idle / top used by cruise move only inside fixed windows and only after
//     LEARN_STABLE_MS of steady, plausible readings.
// A3  Keep the two outputs OUT_DIFF_MV (0.8 V) apart at the top: output 2 tops out at OUT2_MAX_MV
//     (hardware), so output 1 is capped at OUT2_MAX_MV - OUT_DIFF_MV (~97 % pedal).
//       pass-through (OFF / READY / FAULT, or the driver above cruise): copy BOTH real sensors, so the
//         PCM can still see a real pedal sensor fault; only the floors and the caps are applied.
//       cruise: output 2 = output 1 + OUT_DIFF_MV (constant).
//
// 固定安全下限（所有狀態）、學習值只在範圍內且要穩定 100 ms；兩路在最上面保持 0.8 V。
// 直通時照抄兩路真實訊號只加上下限；定速時輸出 2 = 輸出 1 + 0.8 V。
#pragma once
#include <stdint.h>
#include "config.h"

#define OUT1_MAX_MV (OUT2_MAX_MV - OUT_DIFF_MV)   // 3548 mV: output 1 cap that keeps 0.8 V at the top

// Nano 5V (AVcc) from the bandgap: sum = n readings of the bandgap against AVcc (B, 2026-11-23).
// Returns 0 when the readings are unusable. / 由 bandgap 讀值算出 Nano 5V
static inline uint16_t vcc_mv_from_bandgap(uint16_t bandgap_mv, uint32_t sum, uint8_t n) {
  if (sum == 0 || n == 0) return 0;
  uint32_t v = ((uint32_t)bandgap_mv * 1023UL * n + sum / 2) / sum;
  return v > 65535UL ? 0 : (uint16_t)v;
}

// ADC count -> mV with the measured Nano 5V / ADC 讀值換成 mV（用量到的 Nano 5V）
static inline uint16_t adc_mv(int16_t adc, uint16_t vcc_mv) {
  if (adc < 0) adc = 0;
  if (adc > 1023) adc = 1023;
  return (uint16_t)(((uint32_t)adc * vcc_mv + 511UL) / 1023UL);
}

struct OutCmd {
  uint16_t mv1, mv2;     // what the outputs are told to give
  bool at_floor;         // an output was raised to its floor
  bool at_max;           // an output was cut at its cap (the pedal asked for more)
};

static inline OutCmd limit_passthrough(uint16_t in1_mv, uint16_t in2_mv) {
  OutCmd c = {in1_mv, in2_mv, false, false};
  if (c.mv1 < OUT_FLOOR1_MV) { c.mv1 = OUT_FLOOR1_MV; c.at_floor = true; }
  if (c.mv2 < OUT_FLOOR2_MV) { c.mv2 = OUT_FLOOR2_MV; c.at_floor = true; }
  if (c.mv1 > OUT1_MAX_MV)   { c.mv1 = OUT1_MAX_MV;   c.at_max = true; }
  if (c.mv2 > OUT2_MAX_MV)   { c.mv2 = OUT2_MAX_MV;   c.at_max = true; }
  return c;
}

// RLY_SW OPEN (relay off: the PCM gets the real pedal through the NC contacts, not this output):
// copy both pedal readings exactly, NO floors and NO 0.8 V cap (2026-11-23), so the output already
// equals the pedal when RLY_SW is switched to GND. Only the hardware top remains (the PWM cannot go above
// the table's last point, ~4.35 V; mv_to_duty() gives duty 255 there): at_max is set when pedal 2 is above
// OUT2_MAX_MV. As soon as RLY_SW is at GND, limit_passthrough() (floors + caps) is used again.
// RLY_SW open（PCM 吃踏板）：兩路完全照抄，不加下限、不加 0.8 V 上限；只剩硬體最高約 4.35 V。
static inline OutCmd limit_follow(uint16_t in1_mv, uint16_t in2_mv) {
  OutCmd c = {in1_mv, in2_mv, false, false};
  if (c.mv2 > OUT2_MAX_MV) c.at_max = true;
  return c;
}

static inline OutCmd limit_cruise(uint16_t out1_mv) {
  OutCmd c = {out1_mv, 0, false, false};
  if (c.mv1 < OUT_FLOOR1_MV) { c.mv1 = OUT_FLOOR1_MV; c.at_floor = true; }
  if (c.mv1 > OUT1_MAX_MV)   { c.mv1 = OUT1_MAX_MV;   c.at_max = true; }
  c.mv2 = (uint16_t)(c.mv1 + OUT_DIFF_MV);
  if (c.mv2 < OUT_FLOOR2_MV) c.mv2 = OUT_FLOOR2_MV;     // floor 1 + 0.8 V is 1 mV under floor 2
  return c;
}

// Learned released (idle) and floor (top) of pedal 1, in ADC counts, for cruise.
//   idle: starts at REL1_ADC, may only go DOWN, never below LEARN_IDLE_MIN_ADC (= the output floor)
//   top:  starts at P1_MAX_INIT, may only go UP, never above LEARN_TOP_MAX_ADC
// A reading counts only when pedal 1 stayed within LEARN_STABLE_ADC for LEARN_STABLE_MS and
// pedal 2 - pedal 1 was within PEDAL_DIFF_ADC +- LEARN_DIFF_TOL_ADC the whole time.
// C2 (review 3c): idle takes the HIGHEST reading of the steady window and top the LOWEST, so one
// sample inside the window (159 -> 155 -> 159, or 745 -> 749 -> 745) cannot move them; a new value is
// accepted only when the whole window has moved there for LEARN_STABLE_MS.
struct RangeLearner {
  int16_t idle = REL1_ADC, top = P1_MAX_INIT;
  int16_t lo = 0, hi = 0;
  uint32_t t0 = 0;
  bool tracking = false;
  bool was_steady = false;   // the last window was steady and nothing has moved since

  void update(int16_t p1, int16_t p2, uint32_t now) {
    int16_t d = p2 - p1;
    bool plausible = d >= PEDAL_DIFF_ADC - LEARN_DIFF_TOL_ADC && d <= PEDAL_DIFF_ADC + LEARN_DIFF_TOL_ADC;
    if (!plausible) { tracking = was_steady = false; return; }
    if (!tracking) { lo = hi = p1; t0 = now; tracking = true; return; }
    if (p1 < lo) lo = p1;
    if (p1 > hi) hi = p1;
    if (hi - lo > LEARN_STABLE_ADC) { lo = hi = p1; t0 = now; was_steady = false; return; }   // moving: start again
    if ((uint32_t)(now - t0) < LEARN_STABLE_MS) return;
    if (hi < idle && hi >= LEARN_IDLE_MIN_ADC) idle = hi;   // every sample of the window was this low or lower
    if (lo > top && lo <= LEARN_TOP_MAX_ADC) top = lo;       // every sample of the window was this high or higher
    was_steady = true;
    lo = hi = p1; t0 = now;    // next window starts fresh, so a slow drift is learned window by window
  }

  // pedal 1 steady (and plausible) for at least LEARN_STABLE_MS
  bool steady(uint32_t) const { return tracking && was_steady; }
};
