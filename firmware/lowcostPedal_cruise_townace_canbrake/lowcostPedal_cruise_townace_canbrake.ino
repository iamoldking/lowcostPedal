// lowcostPedal_cruise_townace_canbrake.ino - cruise control for lowcostPedal_v01 on the Toyota Town Ace,
// CAN-brake variant: brake cancel from CAN 0x0A1 bit only (BRAKE_SOURCE 1, 2026-11-30)
// lowcostPedal_v01 的 Town Ace 定速巡航程式（CAN 煞車版：只用 CAN 煞車位元解除，不用 A6）
//
// Personal research project: read the safety notice in the top-level README.md.
// 個人研究專案：使用前請先讀最上層 README.md 的安全警告。
// Step 1 changes: D6 = master switch input (PIN_RLY_STATE), D4 = PIN_LED_READY,
//   D7 = PIN_LED_CRUISE, no D2 speed pulses, no A7 clutch.
// Step 2: speed, gear, handbrake from CAN (townace_can.*); 0x0A1 timeout 100 ms.
// Step 3: 4-button stalk (stalk.*), states OFF/READY/CRUISE(+OVERRIDE)/FAULT, D4/D7 LEDs.
// Step 4: cancel to READY (brake = BRAKE_SOURCE: CAN 0x0A1 bit by default, gear, handbrake, < CRUISE_CANCEL_KPH) and FAULT (CAN timeouts,
//         PCM 5V, pedal plausibility) in cruise_checks.*.
// Step 5: PID on CAN km/h every 100 ms, 60 % pedal limit, rate limit +0.5 % / -4 % per 100 ms
//         with anti-windup, AREF / PWM rail 4.97 V (cruise_ctrl.*).
//         Driver presses > cruise + 3 %: OVERRIDE (pedal); lets go: COAST at 0 % until
//         speed < set - 1 km/h; then RECOVER +3 %/100 ms to the old output, then PID.
// Step 5b: CAN normal mode, sends 0x1A6 SCM_BUTTONS every 20 ms (scm_buttons.h); stops
//         sending on TX errors / bus-off. CAN_SEND_1A6 0 = listen-only.
// Debug: CAN_SEND_DEBUG 1 also sends 0x5A6 PEDAL_VOLTS (pedal_volts.h) and 0x5A7 PEDAL_DEBUG
//         (pedal_debug.h: state, reason, inputs, reset cause, boot count, loop time) every 50 ms each,
//         alternating on TX buffer 1, for a CAN monitor display. 0x1A6 keeps TX buffer 0 (higher priority).
//
// Based on cruiseControl / nolcd.ino by drcat (Apache License 2.0, see LICENSE).
// https://github.com/dkotin/cruiseControl
// 來源：cruiseControl / nolcd.ino（作者 drcat，Apache License 2.0，見 LICENSE）
// Changes: lowcostPedal_v01 pins, own PID (no millis()), speed by interrupt,
// learned pedal 2 relation, speed timeout, watchdog, CAN init only.
// 改了什麼：換成 lowcostPedal_v01 的腳位、自己寫 PID（不用 millis()）、
//           車速改用 interrupt、自動學習踏板 2 的關係、車速 timeout、
//           watchdog、CAN 只做 init。
//
// Board : Arduino Nano (ATmega328P 16 MHz)
// 板子：Arduino Nano（ATmega328P 16 MHz）
//
// How it works / 動作說明
//  BYPASS : FORM_PCM_1/2 = pedal sensor 1/2 (mirror)
//           照抄：FORM_PCM_1/2 = 踏板感測器 1/2 的讀值
//  CRUISE : short press = SET (keep current speed) / CANCEL
//           短按 = SET（記住現在車速）/ CANCEL（取消）
//           long press (1 s) = RESUME last speed
//           長按 1 秒 = RESUME（回到上一次的車速）
//           PID moves output 1 to keep speed; output 2 = output 1 + learned offset
//           PID 調整輸出 1 來維持車速；輸出 2 = 輸出 1 + 學到的差值
//           driver presses more than PID -> driver wins (override)
//           駕駛踩得比 PID 多 → 用駕駛的值（override）
//           brake, no speed, master switch off -> CANCEL (Town Ace rules)
//           煞車、離合器、沒有車速脈衝、繼電器沒吸 → 取消
//  CAN    : reads speed, gear, brake, handbrake (townace_can.*); sends 0x1A6 status (+ debug frames)
//           讀車速、檔位、煞車、手煞車；送出 0x1A6 狀態（和除錯訊息）
//
// After board_init_pwm_tick(): no millis() / delay(). Use board_ms().
// 注意：board_init_pwm_tick() 之後，millis()、delay() 都不能用，計時一律用 board_ms()。

#include <SPI.h>          // SPI for MCP2515 / MCP2515 用 SPI
#include <avr/wdt.h>      // watchdog / 看門狗
#include <avr/eeprom.h>   // boot counter for 0x5A7 / 開機次數（0x5A7 用）
#include "config.h"       // all settings / 所有可以調的設定值
#include "board.h"        // pins, PWM, 1 ms tick / 這塊板子的腳位、PWM、1 ms 計時
#include "mcp2515_min.h"  // small MCP2515 driver / 小型 MCP2515 driver
#include "townace_can.h"  // Town Ace 0x0A1 / 0x20C / 0x384 decode / Town Ace CAN 解碼
#include "stalk.h"        // 4-button cruise stalk on A3 / 定速桿 4 鍵
#include "cruise_checks.h" // cancel / fault rules / 解除與故障條件
#include "cruise_ctrl.h"   // PID, limits, override / coast / recover / 定速油門控制
#include "scm_buttons.h"   // 0x1A6 frame / 0x1A6 訊息
#include "pedal_volts.h"   // 0x5A6 frame (debug volts) / 0x5A6 訊息（除錯用電壓）
#include "pedal_debug.h"   // 0x5A7 frame (debug state) / 0x5A7 訊息（除錯用狀態）
#include "pedal_limits.h"  // output floors / caps / 0.8 V, guarded learning / 輸出上下限、0.8 V、學習保護

static Mcp2515Min can(PIN_CAN_CS);   // MCP2515, /CS = D9 / MCP2515，/CS 接 D9
static bool g_can_ok = false;        // CAN init OK? / CAN 初始化有沒有成功
#define CAN_SENDS (CAN_SEND_1A6 || CAN_SEND_DEBUG) // normal mode needed / 需要一般模式
static bool g_tx_ok = CAN_SENDS;     // still allowed to send / 還可以送（錯誤太多就停）
static uint16_t g_tx_sent = 0, g_tx_busy = 0; // 0x1A6 sent / skipped (TX buffer busy) / 送出／略過次數
static TownAceCan g_tac;             // decoded Town Ace CAN signals / 解出來的 Town Ace CAN 訊號
static Stalk g_stalk(BTN_DEBOUNCE_MS, BTN_REPEAT_MS); // cruise stalk / 定速桿
static StalkBtn g_btn_held = BTN_NONE;  // button held now (for 0x1A6) / 現在按著的鍵
static CruiseChecks g_checks;           // cancel / fault rules / 解除與故障規則
static const char *g_fault_now = nullptr; // fault reason this loop (nullptr = OK) / 這一圈的故障原因

// ---- inputs / 輸入（每一圈 loop 都更新）----
static int16_t  g_p1 = 0, g_p2 = 0;           // pedal ADC / 踏板 1、2 的 ADC 值（0–1023，基準 = PCM 5V）
static RangeLearner g_range;                  // learned idle / top of pedal 1, guarded (A1) / 學到的放開值、踩到底值（有保護）
static int16_t  g_idle_p1 = -1, g_idle_p2 = -1; // last idle point / 最近一次踏板放開時的兩路值（-1 = 還沒記到）
static bool     g_brake = false, g_relay_on = false; // 煞車（BRAKE_SOURCE 選的來源）/ 總開關（繼電器有吸）
static bool     g_brake_wire = false;              // A6 stop-lamp wire, always read (debug) / A6 煞車燈線，一定讀（除錯用）
static uint16_t g_speed = 0;                  // km/h from CAN 0x0A1, 0 if timed out / 車速（CAN 逾時為 0）
static uint16_t g_pcm5v = 1023;               // A2 = PCM 5V (1023 when OK) / PCM 5V 檢查
static uint16_t g_btn_adc = 1023;             // cruise stalk ADC / 定速桿 ADC（放開 1023；ON/OFF 1、RES 198、SET 396、CANCEL 621）

// ---- cruise state / 定速狀態 ----
// States (2026-11-20). OVERRIDE is CRUISE with the driver pressing more than the PID.
// 狀態：OFF / READY / CRUISE / FAULT。OVERRIDE = CRUISE 中駕駛踩得比 PID 多（不是獨立狀態）。
// Values match 0x1A6 CRUISE_STATE (0 OFF, 1 READY, 2 CRUISE, 3 OVERRIDE, 4 FAULT).
enum : uint8_t { ST_OFF = 0, ST_READY = 1, ST_CRUISE = 2, ST_FAULT = 4 };
static uint8_t  g_state = ST_OFF;
static bool     g_press_in_cruise = false;    // this SET/RES press started while cruising / 這次按下時已在定速
static uint16_t g_set_speed = 0;              // PID setpoint / 目標車速
static uint16_t g_last_set_speed = 0;         // for RESUME / 上一次 SET 的車速，給 RESUME 用
static CruiseCtrl g_ctrl;                      // throttle while CRUISE / 定速中的油門控制
static int16_t  g_p2_off = PEDAL_DIFF_ADC;    // pedal 2 - pedal 1 at idle: plausibility check before cruise only (A3: outputs use OUT_DIFF_MV) / 只用來檢查踏板合理
static const char *g_cancel_reason = "";      // last cancel / refuse / fault reason / 最後一次取消、拒絕 SET、故障的原因

// ---- commanded outputs, for 0x5A6 / 送出的輸出（給 0x5A6）----
static uint16_t g_out1_mv = 0, g_out2_mv = 0; // after the floor and the table max / 加下限、表上限之後
static bool     g_out_from_cruise = false;    // this loop's output came from cruise / 這一圈輸出來自定速
static bool     g_out2_at_max = false;        // an output was cut at its cap since the last 0x5A7 / 上一幀之後輸出曾被壓在上限
static bool     g_out_at_floor = false;       // an output was raised to its floor since the last 0x5A7 / 上一幀之後輸出曾被抬到下限

// ---- 0x5A7 debug / 除錯 ----
// Reset cause (B1, review 2026-11-23): the optiboot that ships with Arduino AVR clears MCUSR and
// does not pass it on, so the watchdog runs in interrupt + reset mode: the first 125 ms timeout runs
// WDT_vect, which leaves a 32-bit mark in .noinit RAM (kept over a reset, random after power-on);
// the next timeout resets (~250 ms in all, 2026-11-23). At boot: mark found = watchdog. If the loop
// recovers after the first timeout, loop() clears the mark (C3) so a later ordinary reset is not
// reported as a watchdog reset; the slow loop then shows as LOOP_MAX_MS = 255. MCUSR bits are added only when a
// bootloader left them. 0 = cause unknown (power-on, external, brown-out cannot be told apart).
// 重開機原因：watchdog 先觸發中斷、在 .noinit 留記號，再下一次才重開；開機看到記號 = watchdog。
#define WDT_MARK_MAGIC 0x57445452UL                // "WDTR"
static volatile uint32_t g_wdt_mark __attribute__((section(".noinit")));
ISR(WDT_vect) { g_wdt_mark = WDT_MARK_MAGIC; }      // first timeout: note it; the next one resets
static uint8_t  g_reset_cause = 0;            // bits: 8 watchdog, 4 brown-out, 2 external, 1 power-on; 0 = unknown
static uint8_t  g_event_seq = 0;              // +1 whenever state, CTRL_SUB or reason changes (B2) / 狀態一變就 +1
static uint8_t  g_boot_count = 0;             // EEPROM boot counter, low byte / 開機次數
static uint16_t EEMEM ee_boot_count;          // EEPROM word (0xFFFF when new) / EEPROM 裡的開機次數
static uint16_t g_loop_max_ms = 0;            // longest loop since the last 0x5A7 / 兩幀之間最長的一圈

// ---------------------------------------------------------------------------
// ADC value -> PWM duty with the measured table (config.h OUT1_TAB / OUT2_TAB).
// Path: D3/D5 PWM -> RC 1K/220nF -> BC847C -> FORM_PCM_x
// ADC 值 → 想要的 mV → 查實測表得到 duty（線性內插）。
static const uint16_t OUT_TAB1[][2] PROGMEM = OUT1_TAB;
static const uint16_t OUT_TAB2[][2] PROGMEM = OUT2_TAB;
static const uint8_t  OUT_TAB_N = sizeof(OUT_TAB1) / sizeof(OUT_TAB1[0]);

// Nano 5V (ADC reference) measured with the bandgap (B, 2026-11-23); AREF_MV until the first measurement
// Nano 5V（ADC 參考）用 bandgap 量；量到之前先用 AREF_MV
static uint16_t g_vcc_mv = AREF_MV;

// measure the Nano 5V: 32 bandgap readings (~4 ms); first = take it, later = 1/4 step (less noise).
// A value outside VCC_MIN_MV..VCC_MAX_MV is ignored.
static void update_vcc(bool first) {
  uint16_t v = vcc_mv_from_bandgap(BANDGAP_MV, board_bandgap_sum(32), 32);
  if (v < VCC_MIN_MV || v > VCC_MAX_MV) return;
  g_vcc_mv = first ? v : (uint16_t)(((uint32_t)g_vcc_mv * 3 + v + 2) / 4);
}

// ADC (0..1023 of the Nano 5V) -> mV / ADC 值換成 mV
static uint16_t adc_to_mv(int16_t adc) { return adc_mv(adc, g_vcc_mv); }

// mV the output really gets: above the table's last point the duty stays 255
// 輸出實際會得到的 mV：超過表的最後一點就停在 duty 255
static uint16_t table_top_mv(const uint16_t (*tab)[2]) { return pgm_read_word(&tab[OUT_TAB_N - 1][1]); }

// wanted mV -> PWM duty with the measured table (linear between points)
static uint8_t mv_to_duty(const uint16_t (*tab)[2], uint16_t mv) {
  for (uint8_t i = 1; i < OUT_TAB_N; i++) {
    uint16_t d0 = pgm_read_word(&tab[i - 1][0]), v0 = pgm_read_word(&tab[i - 1][1]);
    uint16_t d1 = pgm_read_word(&tab[i][0]),     v1 = pgm_read_word(&tab[i][1]);
    if (mv <= v1) return (uint8_t)(d0 + ((uint32_t)(mv - v0) * (d1 - d0) + (v1 - v0) / 2) / (v1 - v0));
  }
  return 255;                                      // above ~4.35 V: hardware max / 硬體上限
}

// set both outputs from a limited command (pedal_limits.h: floors, caps, 0.8 V). Every output goes
// through here, so the floors hold in every state (2026-11-22: never 0 V; 2026-11-23: A1, A3).
// 所有輸出都經過這裡：固定下限、上限、0.8 V 在任何狀態都成立。
static void output_cmd(const OutCmd &c) {
  pwm_out1(mv_to_duty(OUT_TAB1, c.mv1));    // D3 -> FORM_PCM_1
  pwm_out2(mv_to_duty(OUT_TAB2, c.mv2));    // D5 -> FORM_PCM_2
  uint16_t t1 = table_top_mv(OUT_TAB1), t2 = table_top_mv(OUT_TAB2);
  g_out1_mv = c.mv1 > t1 ? t1 : c.mv1;      // for 0x5A6 / 給 0x5A6
  g_out2_mv = c.mv2 > t2 ? t2 : c.mv2;
  if (c.at_floor) g_out_at_floor = true;    // latched until the next 0x5A7 / 鎖到下一個 0x5A7
  if (c.at_max) g_out2_at_max = true;
}

// pass-through: both real sensors (ADC), floors and caps only (A3: the PCM still sees a real sensor fault)
// 直通：照抄兩路真實踏板，只加上下限
static void output_pedal(int16_t p1, int16_t p2) { output_cmd(limit_passthrough(adc_to_mv(p1), adc_to_mv(p2))); }

// RLY_SW open: follow both pedals exactly, no floors (2026-11-23; pedal_limits.h limit_follow)
// RLY_SW open：完全照抄兩路踏板，不加下限
static void output_follow(int16_t p1, int16_t p2) { output_cmd(limit_follow(adc_to_mv(p1), adc_to_mv(p2))); }

// cruise: output 1 from the controller (ADC), output 2 = output 1 + OUT_DIFF_MV (A3)
// 定速：輸出 1 來自定速，輸出 2 = 輸出 1 + 0.8 V
static void output_cruise(int16_t o1) { output_cmd(limit_cruise(adc_to_mv(o1))); }

// leave CRUISE (or READY) for another state and remember why
// 離開定速：切到指定狀態並記下原因
static void go_state(uint8_t st, const char *why) {
  if (st != g_state || st == ST_FAULT) g_cancel_reason = why;
  g_state = st;
}
static void fault(const char *why) { go_state(ST_FAULT, why); }

// Learn out2 = a*out1 + b from the idle point and the point at SET.
// Returns false if the relation looks wrong (then cruise is not allowed).
// 學習踏板 2 的差值（2026-11-20：斜率固定 1.0，差值用學的）
//   Town Ace 實測 in2 = in1 + 163（放開 163、踩到底 164），斜率就是 1.0。
//   差值 = 最近一次踏板放開時的 p2 − p1；還沒記到放開點就用現在的值。
//   差值不在 PEDAL_DIFF_ADC ± PEDAL_DIFF_TOL_ADC 內 → 回傳 false，不准定速（保留舊的差值）。
static bool learn_p2_offset() {
  int16_t d = (g_idle_p1 >= 0) ? (int16_t)(g_idle_p2 - g_idle_p1) : (int16_t)(g_p2 - g_p1);
  if (d < PEDAL_DIFF_ADC - PEDAL_DIFF_TOL_ADC || d > PEDAL_DIFF_ADC + PEDAL_DIFF_TOL_ADC) return false;
  g_p2_off = d;
  return true;
}

// collect everything the rules need / 把規則要用的輸入收集起來
static CruiseInputs make_inputs(uint32_t now) {
  CruiseInputs in;
  in.brake         = g_brake;
  in.drive_gear_ok = g_tac.driveGearOk(now, GEAR_LOST_MS);
  in.handbrake     = g_tac.handbrake;
  in.speed_ok      = g_tac.speedOk(now, CAN_SPEED_TIMEOUT_MS);
  in.speed_kph     = g_speed;
  in.gear_msg_ok   = g_tac.t_20c && (uint32_t)(now - g_tac.t_20c) <= CAN_SLOW_TIMEOUT_MS;
  in.hb_msg_ok     = g_tac.t_384 && (uint32_t)(now - g_tac.t_384) <= CAN_SLOW_TIMEOUT_MS;
  in.p1 = g_p1; in.p2 = g_p2;
  in.pcm5v_adc     = g_pcm5v;
  return in;
}

// may SET / RES start cruise now? false + reason if not
// 現在可以 SET / RES 嗎？不行就回傳 false 並記下原因
static bool cruise_allowed(uint32_t now) {
#if REQUIRE_RELAY_ON
  if (!g_relay_on) { g_cancel_reason = "master off"; return false; } // pedal goes straight to PCM / 總開關關：踏板直通
#endif
  if (g_fault_now) { g_cancel_reason = g_fault_now; return false; }
  const char *r = CruiseChecks::readyReason(make_inputs(now), false);
  if (r) { g_cancel_reason = r; return false; }
  return true;
}

// start cruise: SET uses current speed, RESUME uses last speed
// 開始定速：SET 用現在車速，RESUME 用上一次的車速
static void engage(uint16_t set_speed, uint32_t now) {
  if (set_speed < CRUISE_SET_MIN_KPH || set_speed > CRUISE_SET_MAX_KPH) { g_cancel_reason = "speed range"; return; } // CRUISE_SET_MIN..MAX_KPH (20-140)
  if (!cruise_allowed(now)) return;                                          // safety fail / 安全條件不 OK
  if (!learn_p2_offset())    { g_cancel_reason = "pedal2 offset"; return; }       // pedal 2 offset out of range / 踏板 2 差值不合理
  g_set_speed = set_speed;                    // target speed / 目標車速
  g_ctrl.start(g_p1, g_tac.speedKph(), g_range.idle, g_range.top); // from the driver's pedal, within 60 % / 從駕駛油門開始，不超過上限
  g_state = ST_CRUISE;
  g_last_set_speed = set_speed;               // remember for RES / 記住給 RES 用
  g_cancel_reason = "";
}

// change the set speed while cruising (SET- / RES+), limited to CRUISE_SET_MIN..MAX_KPH
// 定速中改設定車速（SET- / RES+），限制在 CRUISE_SET_MIN..MAX_KPH
static void adjust_set_speed(int8_t step) {
  int16_t s = (int16_t)g_set_speed + step;
  if (s < CRUISE_SET_MIN_KPH) s = CRUISE_SET_MIN_KPH;
  if (s > CRUISE_SET_MAX_KPH) s = CRUISE_SET_MAX_KPH;
  g_set_speed = (uint16_t)s;
  g_last_set_speed = g_set_speed;
}

// SET while the driver is overriding or coasting: new set speed = current speed (Toyota way,
// 2026-11-20). Limited to CRUISE_SET_MIN..MAX_KPH. Control restarts from the driver's pedal.
// 介入或滑行中按 SET：用目前車速重新設定（原廠做法），限制 CRUISE_SET_MIN..MAX_KPH，從駕駛的油門接手。
static void reset_set_speed_here() {
  uint16_t s = g_speed;
  if (s < CRUISE_SET_MIN_KPH) s = CRUISE_SET_MIN_KPH;
  if (s > CRUISE_SET_MAX_KPH) s = CRUISE_SET_MAX_KPH;
  learn_p2_offset();                            // pedal is pressed: refresh the pedal 2 offset / 順便更新踏板 2 的差值
  g_set_speed = s;
  g_last_set_speed = s;
  g_ctrl.start(g_p1, g_tac.speedKph(), g_range.idle, g_range.top);
  g_cancel_reason = "";
}

// ---------------------------------------------------------------------------
// read all inputs (every loop) / 讀所有輸入（每一圈 loop 呼叫）
static void read_inputs() {
  g_p1 = analogRead(PIN_ACC_IN_1);                        // A0: pedal 1 / 踏板 1
  g_p2 = analogRead(PIN_ACC_IN_2);                        // A1: pedal 2 / 踏板 2
  g_brake_wire = analogRead(PIN_BRAKE) > BRAKE_ON_ADC;    // A6: brake 12V / 煞車燈 12V（分壓 ×0.32）
#if BRAKE_SOURCE == 0
  g_brake  = g_brake_wire;                                // A6 only / 只用 A6
#elif BRAKE_SOURCE == 1
  g_brake  = g_tac.brake_can;                             // CAN 0x0A1 bit only (stale -> 0x0A1 timeout FAULT) / 只用 CAN
#else
  g_brake  = g_brake_wire || g_tac.brake_can;             // either / 任一個
#endif
  g_btn_adc = analogRead(PIN_CRUISE);                     // A3: cruise stalk / 定速桿（外加 1K 上拉）
#if PCM5V_SENSE
  g_pcm5v   = analogRead(PIN_PCM5V);                      // A2: PCM 5V / PCM 5V（正常 1023）
#else
  g_pcm5v   = 1023;                                       // R39 removed: not measured, check passes / 不量
#endif
  g_relay_on = digitalRead(PIN_RLY_STATE) == LOW; // master switch on (J1-7 to GND) / D6：總開關打開

  // A1: idle / top learn only inside fixed windows after 100 ms of steady, plausible readings;
  // one odd sample changes nothing (pedal_limits.h). / 學習值有範圍、要穩定 100 ms，一筆怪讀值改不了
  g_range.update(g_p1, g_p2, board_ms());
  if (g_p1 > P1_IGNORE_BELOW && g_p1 <= g_range.idle + IDLE_BAND && g_range.steady(board_ms())) {
    g_idle_p1 = g_p1;                         // pedal released and steady 100 ms (C2) / 踏板放開且穩定：記下 idle 點（算差值用）
    g_idle_p2 = g_p2;
  }
}

// Cruise stalk -> state machine (plan table)
// 定速桿 → 狀態機
//   ON/OFF : OFF -> READY; READY/CRUISE -> OFF; FAULT -> OFF (clears the fault)
//   SET    : READY -> CRUISE at the current speed; CRUISE -> -2 km/h (held: every 500 ms);
//            during OVERRIDE / COAST -> set speed = current speed
//   RES    : READY -> CRUISE at the last set speed; CRUISE -> +2 km/h (held: every 500 ms)
//   CANCEL : CRUISE -> READY
// The master switch must be on; with it off the state is OFF (FAULT is kept).
static void handle_stalk(uint32_t now) {
  StalkEvents ev = g_stalk.update(g_btn_adc, now);
  g_btn_held = ev.held;

  if (!g_relay_on) {                          // master switch off / 總開關關
    if (g_state == ST_READY || g_state == ST_CRUISE) go_state(ST_OFF, "master off");
    return;
  }

  switch (ev.pressed) {
    case BTN_ONOFF:
      if (g_state == ST_OFF)        { g_state = ST_READY; g_cancel_reason = ""; }
      else if (g_state == ST_FAULT) go_state(ST_OFF, "fault cleared");
      else                          go_state(ST_OFF, "on/off");
      break;
    case BTN_CANCEL:
      if (g_state == ST_CRUISE) go_state(ST_READY, "cancel");
      break;
    case BTN_SET:
      g_press_in_cruise = (g_state == ST_CRUISE);
      if (g_state == ST_READY) engage(g_speed, now);
      else if (g_state == ST_CRUISE) {
        if (g_ctrl.driverActive() && g_ctrl.effPedal(g_p1) > g_ctrl.idle()) {  // foot on the pedal (>= 12 %) while overriding
          reset_set_speed_here(); g_press_in_cruise = false;                  // set = now, no -2 repeat (2026-11-20)
        }
        else adjust_set_speed(-CRUISE_STEP_KPH);                                       // normal cruise: -2 km/h
      }
      break;
    case BTN_RES:
      g_press_in_cruise = (g_state == ST_CRUISE);
      if (g_state == ST_READY) {
        if (g_last_set_speed) engage(g_last_set_speed, now);
        else g_cancel_reason = "no last speed";
      } else if (g_state == ST_CRUISE) adjust_set_speed(+CRUISE_STEP_KPH);
      break;
    default: break;
  }

  // held SET / RES: repeat only if the press started while cruising (no jump right after SET)
  // 按住 SET / RES：只有按下時就在定速才連續加減（剛 SET 時按住不會馬上改速）
  if (g_state == ST_CRUISE && g_press_in_cruise) {
    if (ev.repeat == BTN_SET) adjust_set_speed(-CRUISE_STEP_KPH);
    if (ev.repeat == BTN_RES) adjust_set_speed(+CRUISE_STEP_KPH);
  }
}

// LEDs (plan table)
//   D4 READY : OFF off; READY / CRUISE / OVERRIDE on; FAULT fast blink
//   D7 CRUISE: CRUISE on; OVERRIDE slow blink; otherwise off
static void update_led(uint32_t now) {
  bool ready, cruise;
  switch (g_state) {
    case ST_READY:  ready = true;  cruise = false; break;
    case ST_CRUISE: ready = true;  cruise = g_ctrl.driverActive() ? ((now / LED_SLOW_MS) & 1) : true; break;
    case ST_FAULT:  ready = (now / LED_FAST_MS) & 1; cruise = false; break;
    default:        ready = false; cruise = false; break;
  }
  digitalWrite(PIN_LED_READY,  ready  ? HIGH : LOW);
  digitalWrite(PIN_LED_CRUISE, cruise ? HIGH : LOW);
}

// 0x1A6 SCM_BUTTONS every TX_1A6_PERIOD_MS (plan 5b). Only this ID is ever sent.
// TX errors past CAN_TX_ERR_LIMIT or bus-off -> stop sending until reset (receive goes on).
// 每 20 ms 送一次 0x1A6；只送這個 ID。送出錯誤太多或 bus-off 就停止送出，接收照常。
// TX errors past the limit or bus-off -> stop ALL sending (0x1A6 and 0x5A6) until reset.
// 送出錯誤太多或 bus-off → 0x1A6、0x5A6 都停止送出（重開機才恢復）
static bool tx_still_ok() {
  uint8_t tec = can.tec(), eflg = can.eflg();
  if (tec > CAN_TX_ERR_LIMIT || (eflg & 0x20)) {          // EFLG.TXBO = bus-off
    g_tx_ok = false;
    can.bitModify(0x0F, 0x10, 0x10);                       // CANCTRL.ABAT: drop the pending frames
  }
  return g_tx_ok;
}

static void send_scm_buttons(uint32_t now) {
  static uint32_t t_tx = 0;
  static uint8_t counter = 0;
  if (!CAN_SEND_1A6) return;
  if (!g_can_ok || !g_tx_ok || (uint32_t)(now - t_tx) < TX_1A6_PERIOD_MS) return;
  t_tx = now;
  if (!tx_still_ok()) return;

  static const uint8_t btn_map[] = {SCM_BTN_NONE, SCM_BTN_MAIN, SCM_BTN_RES, SCM_BTN_SET, SCM_BTN_CANCEL}; // StalkBtn -> Honda
  uint8_t st = (g_state == ST_CRUISE && g_ctrl.driverActive()) ? 3 : g_state;  // 3 = OVERRIDE / COAST
  bool main_on = (g_state == ST_READY || g_state == ST_CRUISE);
  CanFrame f;
  f.id = SCM_BUTTONS_ID;
  f.dlc = 8;
  scm_buttons_build(f.data, btn_map[g_btn_held], st,
                    (uint8_t)(g_last_set_speed > 255 ? 255 : g_last_set_speed), main_on, counter);
  if (can.send(f)) { counter = (counter + 1) & 0x0F; g_tx_sent++; }
  else g_tx_busy++;                                        // previous frame not out yet / 上一幀還沒送出
}

// load TX buffer 1 and send (plain register writes: the shared mcp2515_min driver only uses buffer 0)
// 從 TX buffer 1 送出（直接寫暫存器，不改共用的 driver）
static void send_txb1(uint16_t id, const uint8_t *d) {
  can.writeReg(0x41, (uint8_t)(id >> 3));                  // TXB1SIDH
  can.writeReg(0x42, (uint8_t)((id & 0x07) << 5));         // TXB1SIDL, standard ID
  can.writeReg(0x45, 8);                                   // TXB1DLC
  for (uint8_t i = 0; i < 8; i++) can.writeReg(0x46 + i, d[i]); // TXB1D0..D7
  can.bitModify(0x40, 0x08, 0x08);                         // TXB1CTRL.TXREQ: send
}

static void build_pedal_volts(uint8_t *d) {
  static uint8_t counter = 0;
  int16_t diff = g_p2 - g_p1;                              // same rule as cruise_checks.cpp (no debounce)
  PedalVolts v;
  v.in1_mv  = adc_to_mv(g_p1);
  v.in2_mv  = adc_to_mv(g_p2);
  v.out1_mv = g_out1_mv;
  v.out2_mv = g_out2_mv;
  v.pcm5v_ok = g_pcm5v >= PCM5V_MIN_ADC;
  v.diff_ok  = g_p1 > P1_IGNORE_BELOW && g_p2 > P1_IGNORE_BELOW &&
               diff >= PEDAL_DIFF_ADC - PEDAL_DIFF_TOL_ADC && diff <= PEDAL_DIFF_ADC + PEDAL_DIFF_TOL_ADC;
  v.from_cruise = g_out_from_cruise;
  v.counter = counter;
  counter = (counter + 1) & 0x0F;
  pedal_volts_build(d, v);
}

static void build_pedal_debug(uint8_t *d, uint32_t now) {
  static uint8_t counter = 0;
  PedalDebug v;
  v.state = g_state;
  v.sub = (g_state == ST_CRUISE) ? (uint8_t)g_ctrl.sub() : DBG_SUB_NONE;
  v.reason = pedal_debug_reason_code(g_cancel_reason);
  v.flags = (g_relay_on ? DBG_RELAY_ON : 0) | (g_brake ? DBG_BRAKE : 0) |
            (g_tac.driveGearOk(now, GEAR_LOST_MS) ? DBG_GEAR_OK : 0) |
            (g_tac.speedOk(now, CAN_SPEED_TIMEOUT_MS) ? DBG_SPEED_OK : 0) |
            (g_tac.handbrake ? DBG_HANDBRAKE : 0) |
            ((g_state == ST_CRUISE && g_ctrl.driverActive()) ? DBG_DRIVER_ACTIVE : 0) |
            (g_out2_at_max ? DBG_OUT2_AT_MAX : 0) | (g_out_at_floor ? DBG_OUT_AT_FLOOR : 0);
  g_out2_at_max = g_out_at_floor = false;     // latched since the previous 0x5A7 (B2) / 上一幀之後曾經發生
  v.reset_cause = g_reset_cause;
  v.boot_count = g_boot_count;
  v.loop_max_ms = g_loop_max_ms > 255 ? 255 : (uint8_t)g_loop_max_ms;
  g_loop_max_ms = 0;
  v.speed_kph = g_speed > 255 ? 255 : (uint8_t)g_speed;
  v.event_seq = g_event_seq & 0x0F;           // counted where the change happens (B2) / 在變化的地方累加
  v.counter = counter;
  counter = (counter + 1) & 0x0F;
  pedal_debug_build(d, v);
}

// 0x5A6 PEDAL_VOLTS and 0x5A7 PEDAL_DEBUG (debug, CAN_SEND_DEBUG): one of them every
// TX_5A6_PERIOD_MS / 2, alternating, so each goes out every TX_5A6_PERIOD_MS. TX buffer 1 only, so
// 0x1A6 never waits for them. Buffer 1 still busy: try again next loop (the frame is not lost).
// 0x5A6、0x5A7 輪流，各 50 ms 一次，只用 TX buffer 1；buffer 還忙就下一圈再送。
static void send_debug_frames(uint32_t now) {
  static uint32_t t_tx = 0;
  static bool next_is_debug = false;
  if (!CAN_SEND_DEBUG) return;
  if (!g_can_ok || !g_tx_ok || (uint32_t)(now - t_tx) < TX_5A6_PERIOD_MS / 2) return;
  if (!tx_still_ok()) return;
  if (can.readReg(0x40) & 0x08) return;                    // TXB1CTRL.TXREQ: previous frame not out yet
  t_tx = now;
  uint8_t d[8];
  if (next_is_debug) { build_pedal_debug(d, now); send_txb1(PEDAL_DEBUG_ID, d); }
  else               { build_pedal_volts(d);      send_txb1(PEDAL_VOLTS_ID, d); }
  next_is_debug = !next_is_debug;
}

#if SERIAL_DEBUG
// one status line every 500 ms (115200) / 每 500 ms 印一行狀態。欄位意思見 README / explained.html
static void debug_out() {
  static const char *const names[] = {"OFF", "READY", "CRUISE", "OVERRIDE", "FAULT"};
  Serial.print(names[(g_state == ST_CRUISE && g_ctrl.driverActive()) ? 3 : g_state]);  // state / 狀態
  if (g_state == ST_CRUISE) { static const char sc[] = "COVR"; Serial.print('/'); Serial.print(sc[g_ctrl.sub()]); } // Control / Override / coast(V) / Recover
  Serial.print(F(" spd="));  Serial.print(g_speed);                        // speed / 現在車速
  Serial.print(F(" set="));  Serial.print(g_set_speed);                    // target / 目標車速
  Serial.print(F(" p="));    Serial.print(g_p1); Serial.print('/'); Serial.print(g_p2);  // pedal 1/2 / 踏板 1/2
  Serial.print(F(" c1="));   Serial.print(g_ctrl.out1());                  // cruise output 1 / 定速油門值
  Serial.print(F(" rng="));  Serial.print(g_range.idle); Serial.print('-'); Serial.print(g_range.top); // learned range / 學到的範圍
  Serial.print(F(" p2off=")); Serial.print(g_p2_off);  // pedal 2 offset / 踏板 2 差值
  Serial.print(F(" btn="));  Serial.print(g_btn_adc); Serial.print('/'); Serial.print((uint8_t)g_btn_held); // stalk ADC / button / 定速桿 ADC／鍵
  Serial.print(F(" brk="));  Serial.print(g_brake);                        // brake used (BRAKE_SOURCE) / 用來解除的煞車
  Serial.print(F(" brk_wire=")); Serial.print(g_brake_wire);               // A6 wire / A6 煞車燈線
  Serial.print(F(" brk_can="));  Serial.print(g_tac.brake_can);            // CAN 0x0A1 bit / CAN 煞車位元
  Serial.print(F(" rly="));  Serial.print(g_relay_on);                     // relay / 繼電器
  Serial.print(F(" can="));  Serial.print(g_can_ok);                       // CAN init / CAN init 結果
  Serial.print(F(" tx="));   Serial.print(g_tx_ok ? g_tx_sent : 0); if (!g_tx_ok && CAN_SENDS) Serial.print(F("STOP")); // 0x1A6 / 0x1A6 送出
  if (*g_cancel_reason) { Serial.print(F(" last=")); Serial.print(g_cancel_reason); } // last reason / 最後取消原因
  Serial.println();
}
#endif

// ---------------------------------------------------------------------------
// setup(): runs once at power on / 開機只跑一次
void setup() {
  // reset cause for 0x5A7 (B1): watchdog mark from WDT_vect, plus MCUSR if a bootloader left it
  // 重開機原因：WDT 中斷留下的記號；bootloader 沒清 MCUSR 時再加上 MCUSR
  g_reset_cause = (g_wdt_mark == WDT_MARK_MAGIC ? DBG_RST_WATCHDOG : 0) | (MCUSR & 0x0F);
  g_wdt_mark = 0;
  MCUSR = 0;          // clear reset flags / 清掉 reset 原因
  wdt_disable();      // stop WDT left from a watchdog reset / 如果上次是 watchdog reset，先關掉，避免開機又被 reset

  board_init_io();                            // AREF ext, pins (D3/D5 still inputs) / AREF、腳位（D3/D5 還是輸入）
  // Never 0 V (2026-11-22): fast PWM + released pedal FIRST, before Serial and CAN.
  // A2 (2026-11-23): timers and duties are set while D3/D5 are still inputs, then the pins become
  // outputs already carrying the PWM, so setup() never drives them LOW.
  // From here millis()/delay() do not work (MCP2515 init only uses delayMicroseconds()).
  // The bootloader time before setup() (and any reset) still gives ~0 V: turn RLY_SW on after boot.
  // 先設好 PWM 和放開值、再把 D3/D5 打開成輸出，setup() 不會先輸出 LOW。bootloader 那段還是 0 V：開機後才開 RLY_SW。
  board_init_pwm_tick();
  output_cmd(limit_passthrough(REL1_MV, REL2_MV));   // released pedal in mV (no ADC / Nano 5V needed yet)
  board_enable_outputs();
  update_vcc(true);                           // B: measure the Nano 5V once the outputs run (~4 ms) / 量 Nano 5V
  {                                           // boot counter (EEPROM, ~4 ms) / 開機次數
    uint16_t n = eeprom_read_word(&ee_boot_count) + 1;     // new chip: 0xFFFF + 1 = 0
    eeprom_update_word(&ee_boot_count, n);
    g_boot_count = (uint8_t)n;
  }
#if SERIAL_DEBUG
  Serial.begin(115200);
  Serial.println(F("lowcostPedal_cruise start"));
#endif

  // CAN: 500 kbps; normal mode when sending 0x1A6 and/or 0x5A6, else listen-only.
  // Hardware filters: only the 3 IDs TownAceCan uses (2026-11-23, car: FAULT "can 0x0A1 timeout" while
  // parked; the bus has ~1600 frames/s and the MCP2515 only 2 RX buffers, so with "accept all" 0x0A1 was
  // dropped in RX overflows). 0x0A1 (speed, the 100 ms FAULT timeout) gets RX buffer 0 (rolls over to 1)
  // and one buffer-1 slot; 0x20C and 0x384 share buffer 1.
  // CAN：500 kbps；硬體濾波只收 0x0A1、0x20C、0x384（全收時 bus 太忙，車速訊息會被擠掉而誤判 FAULT）
  static const uint16_t kRxIds[6] = {0x0A1, 0x0A1,                 // RXF0, RXF1 -> RX buffer 0
                                     0x0A1, 0x20C, 0x384, 0x384};  // RXF2..RXF5 -> RX buffer 1
  g_can_ok = can.beginFilters(kRxIds, CAN_SENDS ? Mcp2515Min::MODE_NORMAL : Mcp2515Min::MODE_LISTEN_ONLY);
  if (g_can_ok) can.bitModify(0x30, 0x03, 0x03);  // TXB0CTRL.TXP = 3: 0x1A6 (buffer 0) before 0x5A6/0x5A7 (buffer 1)
#if SERIAL_DEBUG
  Serial.println(g_can_ok ? F("MCP2515 init OK (500 kbps)") : F("MCP2515 init FAIL"));
#endif
  if (!g_can_ok) fault("can init");           // no CAN = no speed / 沒有 CAN 就沒有車速

#if USE_WDT
  // 125 ms, interrupt + reset mode (B1): a hang first runs WDT_vect (mark), then resets 125 ms later
  // loop 卡住 125 ms 先進中斷留記號，再 125 ms 才重開（共約 250 ms；重開機時輸出會短暫 0 V）
  cli();
  wdt_reset();
  WDTCSR = _BV(WDCE) | _BV(WDE);
  WDTCSR = _BV(WDIE) | _BV(WDE) | _BV(WDP1) | _BV(WDP0);   // WDTO_120MS
  sei();
#endif
}

// loop(): runs forever (~0.6 ms per loop) / 一直重複（一圈大約 0.6 ms）
void loop() {
  {                                           // B: re-measure the Nano 5V (ADC reference) every VCC_MEASURE_MS
    static uint32_t t_vcc = 0;
    uint32_t t = board_ms();
    if ((uint32_t)(t - t_vcc) >= VCC_MEASURE_MS) { t_vcc = t; update_vcc(false); }
  }
#if USE_WDT
  wdt_reset();                                // (1) feed watchdog / 餵 watchdog：「我還活著」
  WDTCSR |= _BV(WDIE);                        // re-arm the mark interrupt (hardware clears it when it fires)
  if (g_wdt_mark == WDT_MARK_MAGIC) {         // C3: first timeout fired but the loop recovered: not a reset
    g_wdt_mark = 0;                           //     clear it so a later ordinary reset is not called "watchdog"
    g_loop_max_ms = 255;                      //     and report the stall as the slowest possible loop
  }
#endif
  uint32_t now = board_ms();                  // (2) time in ms / 現在時間（ms）
  {                                           // longest loop for 0x5A7 / 記錄最長的一圈
    static uint32_t t_prev = 0;
    if (t_prev && (uint32_t)(now - t_prev) > g_loop_max_ms) g_loop_max_ms = (uint16_t)(now - t_prev);
    t_prev = now;
  }

  // (2b) CAN: decode Town Ace frames (up to 8 per loop; ~1600 frames/s on the bus)
  //      CAN：解 Town Ace 的 frame（每圈最多 8 個）
  if (g_can_ok) {
    CanFrame f;
    for (uint8_t n = 0; n < 8 && can.read(f); n++) g_tac.feed(f, now);
  }
  g_speed = g_tac.speedOk(now, CAN_SPEED_TIMEOUT_MS) ? (uint16_t)(g_tac.speedKph() + 0.5f) : 0; // km/h

  read_inputs();                              // (3) read inputs / 讀所有輸入
  handle_stalk(now);                          // (4) stalk -> ON/OFF, SET, RES, CANCEL / 定速桿 → 狀態機

  // (5) rules every loop (plan "解除條件")
  //     每一圈檢查：板子／訊號問題 → FAULT；駕駛／車輛條件 → 定速中回到 READY
  {
    CruiseInputs in = make_inputs(now);
    g_fault_now = g_checks.faultReason(in, now);         // timers run in every state / 計時一直跑
    if (g_fault_now && (g_state == ST_READY || g_state == ST_CRUISE)) {
      fault(g_fault_now);
    } else if (g_state == ST_CRUISE) {
      const char *r = CruiseChecks::readyReason(in, true);
      if (r) go_state(ST_READY, r);
    }
  }

  // (6) PID every PID_PERIOD_MS with the CAN speed (km/h, 0.01 resolution)
  //     每 100 ms：用 CAN 車速算 PID（gain 在第 5 步重調）
  static uint32_t t_pid = 0;
  if ((uint32_t)(now - t_pid) >= PID_PERIOD_MS) {
    t_pid = now;
    if (g_state == ST_CRUISE) g_ctrl.tick(g_set_speed, g_tac.speedKph()); // PID / recover ramp / PID 與回升
  }
#if SERIAL_DEBUG
  static uint32_t t_dbg = 0;                  // debug line every 500 ms / 每 500 ms 印一行狀態
  if ((uint32_t)(now - t_dbg) >= 500) { t_dbg = now; debug_out(); }
#endif

  // (7) output / 輸出
  // RULE (2026-11-20): while cruising the driver always has more authority than the
  //   program. Output = the driver's pedal whenever it counts (>= idle + 12 %) and is higher
  //   than the cruise output. A pedal below 12 % is a resting foot: treated as released.
  //   OVERRIDE / COAST: the cruise side contributes idle (0 %).
  // 原則：定速中人的權限永遠大於程式。踏板 ≥ 12% 而且比定速高，就輸出駕駛的踏板；
  //       12% 以下當成腳只是放著，視為放開。介入／滑行時定速這邊給 0%。
  if (g_state == ST_CRUISE) {
    bool use_cruise = g_ctrl.loop(g_p1, g_tac.speedKph(), g_set_speed);
    int16_t c = use_cruise ? g_ctrl.out1() : g_ctrl.idle();   // cruise side / 定速這邊
    g_out_from_cruise = !(g_ctrl.effPedal(g_p1) > c);
    if (!g_out_from_cruise) output_pedal(g_p1, g_p2);           // driver counts and is higher / 駕駛為主
    else                    output_cruise(c);                   // cruise (or 0 % while coasting), out2 = out1 + 0.8 V / 定速
  } else {
    g_out_from_cruise = false;
    if (g_relay_on) output_pedal(g_p1, g_p2);                   // RLY_SW at GND (PCM gets this output): floors + caps
    else            output_follow(g_p1, g_p2);                  // RLY_SW open (PCM gets the pedal): exact copy, no floor
                                                                // RLY_SW 接地：照抄＋上下限；open：完全照抄
  }

  {                                           // (7b) B2: count every change of state, CTRL_SUB or reason
    static uint8_t last_state = 0xFF, last_sub = 0xFF;
    static const char *last_reason = nullptr;
    uint8_t sub = (g_state == ST_CRUISE) ? (uint8_t)g_ctrl.sub() : DBG_SUB_NONE;
    if (last_state != 0xFF && (g_state != last_state || sub != last_sub || g_cancel_reason != last_reason))
      g_event_seq++;
    last_state = g_state; last_sub = sub; last_reason = g_cancel_reason;
  }

  send_scm_buttons(now);                      // (8) 0x1A6 every 20 ms / 每 20 ms 送 0x1A6
  send_debug_frames(now);                     // (8b) 0x5A6 + 0x5A7, 50 ms each (debug) / 各 50 ms 送一次（除錯）
  update_led(now);                            // (9) LED / 更新 LED
}
