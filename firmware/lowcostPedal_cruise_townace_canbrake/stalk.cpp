// stalk.cpp - see stalk.h
#include "stalk.h"
#include "config.h"

StalkBtn Stalk::classify(uint16_t adc) {
  if (adc <= BTN_ONOFF_MAX_ADC)  return BTN_ONOFF;
  if (adc <= BTN_RES_MAX_ADC)    return BTN_RES;
  if (adc <= BTN_SET_MAX_ADC)    return BTN_SET;
  if (adc <= BTN_CANCEL_MAX_ADC) return BTN_CANCEL;
  return BTN_NONE;
}

StalkEvents Stalk::update(uint16_t adc, uint32_t now) {
  StalkEvents ev;
  StalkBtn raw = classify(adc);

  // debounce: the raw button must stay the same for debounce_ms
  if (raw != cand_) { cand_ = raw; t_cand_ = now; }
  if (cand_ != stable_ && (uint32_t)(now - t_cand_) >= debounce_ms_) {
    stable_ = cand_;
    if (stable_ != BTN_NONE) {
      ev.pressed = stable_;
      t_repeat_ = now;
    }
  }

  // SET / RES held: repeat every repeat_ms (first repeat repeat_ms after the press)
  if ((stable_ == BTN_SET || stable_ == BTN_RES) && ev.pressed == BTN_NONE &&
      (uint32_t)(now - t_repeat_) >= repeat_ms_) {
    ev.repeat = stable_;
    t_repeat_ += repeat_ms_;
  }

  ev.held = stable_;
  return ev;
}
