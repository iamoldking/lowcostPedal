// board.cpp - lowcostPedal_v01 hardware layer (see board.h)
#include "board.h"

static volatile uint32_t s_tick_ms = 0;

ISR(TIMER1_COMPA_vect) { s_tick_ms++; }

void board_init_io() {
  // ADC reference = AVcc (Nano 5V). R38 (PCM 5V -> AREF) was removed 2026-11-23 (back-feed when the
  // board has no 12 V), so the AREF pin carries nothing external and DEFAULT is safe. If R38 is ever
  // fitted again, DEFAULT would short AVcc to the PCM 5V: go back to EXTERNAL first.
  // ADC 參考 = Nano 5V（R38 已拔，AREF 沒接外部電壓）。R38 裝回去前一定要先改回 EXTERNAL。
  analogReference(DEFAULT);

  pinMode(PIN_LED_READY, OUTPUT);
  digitalWrite(PIN_LED_READY, LOW);
  pinMode(PIN_LED_CRUISE, OUTPUT);
  digitalWrite(PIN_LED_CRUISE, LOW);

  // D3 / D5 (pedal outputs) stay inputs here, as after reset. setup() sets the timers and the
  // released-pedal duties first, then board_enable_outputs() makes them outputs that already carry
  // the PWM: no LOW is ever driven on them (A2, review 2026-11-23).
  // D3/D5 這裡不設成 LOW 輸出；PWM 和放開值設好後才由 board_enable_outputs() 打開。

  pinMode(PIN_RLY_STATE, INPUT);      // master switch, read only (the coil pulls it to 5V when off)
  pinMode(PIN_SPEED, INPUT);          // not used
  pinMode(PIN_CRUISE, INPUT);         // external 1K pull-up to PCM 5V (internal one off)
}

void board_init_pwm_tick() {
  uint8_t s = SREG;
  cli();
  // Timer0: fast PWM (mode 3), clk/1 -> 62.5 kHz. Overflow IRQ off (stops millis()).
  TIMSK0 = 0;
  TCCR0A = _BV(WGM01) | _BV(WGM00);   // OC0B disconnected until pwm_out2() > 0
  TCCR0B = _BV(CS00);
  OCR0B  = 0;
  // Timer2: fast PWM (mode 3), clk/1 -> 62.5 kHz.
  TIMSK2 = 0;
  TCCR2A = _BV(WGM21) | _BV(WGM20);   // OC2B disconnected until pwm_out1() > 0
  TCCR2B = _BV(CS20);
  OCR2B  = 0;
  // Timer1: CTC, clk/64, OCR1A 249 -> 1 kHz tick. (D9/D10 PWM not used.)
  TCCR1A = 0;
  TCCR1B = _BV(WGM12) | _BV(CS11) | _BV(CS10);
  OCR1A  = 249;
  TCNT1  = 0;
  TIMSK1 = _BV(OCIE1A);
  SREG = s;
}

uint32_t board_ms() {
  uint8_t s = SREG;
  cli();
  uint32_t t = s_tick_ms;
  SREG = s;
  return t;
}

void board_delay_ms(uint16_t ms) {
  uint32_t t0 = board_ms();
  while ((uint32_t)(board_ms() - t0) < ms) { }
}

void pwm_out1(uint8_t duty) {         // D3 = PD3 = OC2B
  if (duty == 0) {
    TCCR2A &= ~_BV(COM2B1);
    PORTD  &= ~_BV(PD3);
  } else {
    OCR2B   = duty;
    TCCR2A |= _BV(COM2B1);
  }
}

void pwm_out2(uint8_t duty) {         // D5 = PD5 = OC0B
  if (duty == 0) {
    TCCR0A &= ~_BV(COM0B1);
    PORTD  &= ~_BV(PD5);
  } else {
    OCR0B   = duty;
    TCCR0A |= _BV(COM0B1);
  }
}

float board_measure_aref_v() {
  // REFS = 01 (AVcc, as analogReference(DEFAULT)), MUX = 1110 (1.1 V bandgap)
  ADMUX = 0x4E;
  uint16_t r = 0;
  for (uint8_t i = 0; i < 12; i++) {  // ~1.2 ms: let the bandgap settle
    ADCSRA |= _BV(ADSC);
    while (ADCSRA & _BV(ADSC)) { }
    r = ADC;
  }
  // next analogRead() rewrites ADMUX by itself
  if (r == 0) return 0.0f;
  return 1.1f * 1023.0f / (float)r;
}

uint32_t board_bandgap_sum(uint8_t n) {
  ADMUX = 0x4E;                       // REFS = 01 (AVcc), MUX = 1110 (1.1 V bandgap)
  uint32_t sum = 0;
  for (uint8_t i = 0; i < n + 4; i++) {
    ADCSRA |= _BV(ADSC);
    while (ADCSRA & _BV(ADSC)) { }
    if (i >= 4) sum += ADC;           // first 4: let the bandgap / sample cap settle
  }
  return sum;                         // next analogRead() rewrites ADMUX by itself
}

// D3 / D5 to outputs; call after board_init_pwm_tick() and the first output_cmd() (A2).
// PWM 已經設好放開值之後才把 D3/D5 打開成輸出。
void board_enable_outputs() {
  pinMode(PIN_ACC_OUT_1, OUTPUT);
  pinMode(PIN_ACC_OUT_2, OUTPUT);
}
