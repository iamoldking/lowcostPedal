// board.h - lowcostPedal_v01 hardware layer, Toyota Town Ace cruise version
// MCU: Arduino Nano (ATmega328P, 16 MHz). CAN: MCP2515 (8 MHz crystal Y3) + MCP2551.
//
// Town Ace version (2026-11-20):
//  - D6 is an INPUT only: it reads the master switch (RLY_SW, J1-7). The relay coil
//    current goes through that physical switch, not through D6.
//  - D7 drives the new "cruise active" LED (flying wire, 1 kOhm to the LED, LED to GND).
//  - D4 LED renamed PIN_LED_READY.
//  - D2 speed pulse and A7 clutch are NOT used (speed comes from CAN 0x0A1, automatic
//    gearbox). Both pins are plain inputs; leave J1-15 / J1-17 unconnected.
//  - A3 has an external 1 kOhm pull-up to PCM 5V, so the internal pull-up stays off.
#pragma once
#include <Arduino.h>

// ---------------------------------------------------------------------------
// Pin map (source: lowcostPedal_v01/lowcostPedal.kicad_pcb, footprint U1)
//  Nano pad  Arduino  Net            Use
//   4        A0       A0_ACC_1       pedal sensor 1 in   (R22 1K  <- FORM_PEDAL_1)
//   5        A1       A1_ACC_2       pedal sensor 2 in   (R23 1K  <- FORM_PEDAL_2)
//   6        A2       PCM_5V_A2      PCM 5V              (R39 removed 2026-11-23: not connected, not read)
//   7        A3       A3_CRUISE      cruise switch       (PT1 -> R34 10R -> R16 10K, C18 220nF)
//  10        A6       A6_BRAKE       brake lamp 12V      (R18 10K / R19 4.7K divider)
//  11        A7       A7_CLUTCH      NOT USED (automatic gearbox)
//   3        AREF     PCM_5V_VREF    -                   (R38 removed 2026-11-23) => analogReference(DEFAULT) = Nano 5V
//  20        D2       D2_SPEED       NOT USED (speed from CAN). Input, no pull-up
//  21        D3       D3_ACC_OUT_1   PWM -> RC 1K/220nF -> Q1 BC847C -> FORM_PCM_1   (Timer2 OC2B)
//  22        D4       D4_LED         LED D2 = READY      (R14 1K)
//  23        D5       D5_ACC_OUT_2   PWM -> RC 1K/220nF -> Q2 BC847C -> FORM_PCM_2   (Timer0 OC0B)
//  24        D6       D6_RLY_STATE   INPUT: master switch (RLY_SW = J1-7). LOW = switch on, relay on
//  25        D7       (no net)       LED "cruise active", flying wire + 1K
//  27        D9       CS_MCP2515     MCP2515 /CS
//  29,30,1   D11,D12,D13             MOSI, MISO, SCK -> MCP2515
//  MCP2515 /INT is NOT connected -> the code polls the chip.
// ---------------------------------------------------------------------------
#define PIN_ACC_IN_1   A0
#define PIN_ACC_IN_2   A1
#define PIN_PCM5V      A2
#define PIN_CRUISE     A3
#define PIN_BRAKE      A6
#define PIN_CLUTCH     A7   // not used
#define PIN_SPEED      2    // not used
#define PIN_ACC_OUT_1  3
#define PIN_LED_READY  4
#define PIN_ACC_OUT_2  5
#define PIN_RLY_STATE  6    // input only
#define PIN_LED_CRUISE 7
#define PIN_CAN_CS     9

// Step 1: call first in setup(). Sets the ADC reference = AVcc (Nano 5V) and all pins.
void board_init_io();

// Step 2: call AFTER the MCP2515 is set up.
//  - Timer0 + Timer2 -> fast PWM 62.5 kHz on D5 / D3 (the RC filter is 723 Hz,
//    so the default 490/976 Hz PWM would give volts of ripple).
//  - Timer1 -> 1 kHz tick.
//  After this call millis(), micros(), delay() and Serial.parseInt() DO NOT WORK.
//  Use board_ms() / board_delay_ms(). delayMicroseconds() still works.
void board_init_pwm_tick();
void board_enable_outputs();   // D3/D5 to outputs AFTER the PWM duties are set (A2) / PWM 設好後才打開輸出

uint32_t board_ms();
void     board_delay_ms(uint16_t ms);

// duty 0..255. 0 = pin held LOW (true 0 V), 255 = pin HIGH.
void pwm_out1(uint8_t duty);          // D3 -> FORM_PCM_1
void pwm_out2(uint8_t duty);          // D5 -> FORM_PCM_2

// Rough Nano 5V (AVcc) value: measures the internal 1.1 V bandgap against AVcc.
// Bandgap tolerance is about +-10 %, so use it only as a sanity check.
float board_measure_aref_v();
// Sum of n bandgap readings against AVcc (4 settling reads first). ~(n + 4) x 0.1 ms. For
// vcc_mv_from_bandgap() in pedal_limits.h. / bandgap 讀 n 次的總和
uint32_t board_bandgap_sum(uint8_t n);
