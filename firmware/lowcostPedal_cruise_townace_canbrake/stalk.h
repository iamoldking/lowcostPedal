// stalk.h - Toyota cruise stalk (4 buttons on one resistor ladder, read on A3)
// Turns the A3 ADC value into debounced button events. Pure logic, no pins:
// the caller passes the ADC value and board_ms().
#pragma once
#include <Arduino.h>

enum StalkBtn : uint8_t {
  BTN_NONE = 0,
  BTN_ONOFF,     // 0 ohm
  BTN_RES,       // RES / RES+ (240 ohm)
  BTN_SET,       // SET / SET- (630 ohm)
  BTN_CANCEL,    // 1.54 kohm
};

struct StalkEvents {
  StalkBtn pressed = BTN_NONE;   // a button became stable this loop (once per press)
  StalkBtn repeat  = BTN_NONE;   // SET or RES still held: one event every repeat_ms
  StalkBtn held    = BTN_NONE;   // button held right now (debounced), for 0x1A6
};

class Stalk {
 public:
  // ON/OFF acts once per press; holding it does nothing more (2026-11-20)
  Stalk(uint16_t debounce_ms, uint16_t repeat_ms)
    : debounce_ms_(debounce_ms), repeat_ms_(repeat_ms) {}

  static StalkBtn classify(uint16_t adc);    // ADC -> button (thresholds in config.h)
  StalkEvents update(uint16_t adc, uint32_t now);

 private:
  uint16_t debounce_ms_, repeat_ms_;
  StalkBtn cand_ = BTN_NONE, stable_ = BTN_NONE;
  uint32_t t_cand_ = 0, t_repeat_ = 0;
};
