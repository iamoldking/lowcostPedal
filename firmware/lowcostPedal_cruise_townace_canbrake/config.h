// config.h - settings for lowcostPedal_cruise_townace. Change values here, not in the .ino.
// Units: "ADC" = Nano 10-bit ADC count, 0..1023 of the Nano 5V rail (AVCC reference, see AREF_MV).
// 2026-11-23 removed R38 (J3-1 PCM 5V -> AREF) and R39 (J3-1 -> A2): with the board's 12 V off the
// PCM 5V back-fed the Nano rail through AREF. The ADC now uses the Nano's own 5V (analogReference(DEFAULT)),
// and the PCM 5V is no longer measured (PCM5V_SENSE 0).
// 2026-11-23 拔掉 R38、R39（板子沒 12V 時 PCM 5V 經 AREF 倒灌）；ADC 改用 Nano 自己的 5V 當參考。
#pragma once
#include <stdint.h>   // MV_TO_ADC uses uint32_t / int16_t

// ---- CAN ------------------------------------------------------------------------------
// 1 = normal mode: ACKs frames and sends 0x1A6 SCM_BUTTONS every TX_1A6_PERIOD_MS (plan 5b).
// 0 = listen-only: never ACKs, never sends (receive still works).
#define CAN_SEND_1A6         1
// 1 = also send 0x5A6 PEDAL_VOLTS (pedal in 1/2, commanded out 1/2 volts + flags; pedal_volts.h)
// and 0x5A7 PEDAL_DEBUG (state, reason, inputs, reset cause, boot count, loop time; BO_ 1447, pedal_debug.h)
// every TX_5A6_PERIOD_MS each, for a CAN monitor display (UNO + LCD). Debug only.
// 0 = never sent (the board behaves as before).
// 1 = 送 0x5A6 給 CAN 除錯顯示器看電壓；0 = 不送（跟加這功能之前一樣）。
#define CAN_SEND_DEBUG       1
// Sending stops (until reset) when the TX error counter passes this (127 = error passive)
// or the chip goes bus-off.
#define CAN_TX_ERR_LIMIT     96

// ---- analog output calibration (D3/D5 PWM -> RC -> BC847C emitter follower) ---
// Output volts come from a MEASURED duty -> mV table (OUT1_TAB / OUT2_TAB below), not from a fixed
// Vbe: the real Vbe is 0.53-0.62 V (lower at low current), the old 0.65 V guess made the outputs
// 0.03-0.12 V too high (2026-11-22, meter-checked +-0.011 V).
// 輸出電壓用實測的 duty → mV 表，不再假設 Vbe 固定 0.65 V（舊算法會高 0.03–0.12 V）。
// The table was measured with the Nano 5V rail = 4.97 V (7805 on J1 12 V). On USB power (~4.76 V)
// the outputs come out ~4 % lower: test on the bench with J1 12 V. Re-measure with
// firmware/tests/t07d_out_sweep for another board (the transistors differ).
// 表是在 Nano 5V = 4.97 V（J1 12V 供電）量的；USB 供電會低約 4%。換板子要用 t07d 重新量。
// ADC reference = Nano 5V rail (AVcc). Its real value is MEASURED by the firmware (2026-11-23, "B"):
// the ATmega's internal ~1.1 V bandgap is read against AVcc, Nano 5V = BANDGAP_MV * 1023 / reading, at boot
// and every VCC_MEASURE_MS; ADC -> mV uses that value, so a different supply (USB ~4.76 V) is corrected.
// AREF_MV is only the nominal value: used until the first measurement, when a measurement is out of
// VCC_MIN_MV..VCC_MAX_MV, and to turn the mV constants below into ADC counts at compile time.
// ADC 參考 = Nano 5V；程式用晶片內部約 1.1 V 的 bandgap 量出 Nano 5V 實際值（開機和每秒），換算都用量到的值。
#define AREF_MV              4970   // nominal Nano 5V (7805 on J1 12 V, meter 4.97 V 2026-11-19 / 11-22)
// This chip's bandgap, mV. Every ATmega328P differs (1.0-1.2 V). 2026-11-22 meter calibration: 1.084 V.
// Calibrate: meter on J3-3 (pedal 2, RLY_SW open, released) vs the LCD pedal 2; new = old * meter / LCD.
// 這顆晶片的 bandgap（每顆不同）。校正：電表 J3-3 對 LCD 踏板 2，新值 = 舊值 × 電表 ÷ LCD。
#define BANDGAP_MV           1084
#define VCC_MEASURE_MS       1000   // re-measure the Nano 5V this often (~4 ms each time)
#define VCC_MIN_MV           4500   // a measurement outside this window is ignored (keeps the last value)
#define VCC_MAX_MV           5300
#define MV_TO_ADC(mv)        ((int16_t)(((uint32_t)(mv) * 1023UL + AREF_MV / 2) / AREF_MV))      // rounded
#define MV_TO_ADC_UP(mv)     ((int16_t)(((uint32_t)(mv) * 1023UL + AREF_MV - 1) / AREF_MV))      // rounded up
// duty -> output mV (Q1 / Q2 emitter, R28 / R29 4.7K load). Increasing mV, first point {0, 0}.
#define OUT1_TAB { {0,0},{46,362},{59,605},{72,845},{85,1088},{97,1314},{110,1560},{123,1810}, \
                   {136,2057},{149,2310},{162,2563},{174,2796},{187,3051},{200,3300},{213,3548}, \
                   {226,3797},{239,4047},{251,4278},{255,4353} }
#define OUT2_TAB { {0,0},{46,362},{59,600},{72,845},{85,1088},{97,1314},{110,1557},{123,1805}, \
                   {136,2055},{149,2305},{162,2558},{174,2791},{187,3044},{200,3299},{213,3544}, \
                   {226,3794},{239,4042},{251,4273},{255,4348} }
// Output max ~4.35 V: pedal 2 above that (pedal 1 above ~98 %) is cut (hardware, next PCB).

// NEVER 0 V on the pedal wires (2026-11-22: 0 V = DTC). From the first lines of setup() the
// outputs give the released pedal, and in every state they never go below the fixed floors below.
// Town Ace pedal, METER on J3-4 / J3-3 with RLY_SW to GND (pure pedal), 2026-11-23:
// released 0.800 / 1.598 V, floor 3.620 / 4.420 V, difference 0.798 / 0.800 V.
// (Before: 0.773 / 1.574 V from the ADC, 27 / 24 mV too low.)
// 踏板輸出絕對不送 0 V：setup() 一開始就輸出踏板放開值，任何狀態都不低於下面的固定下限。
#define REL1_MV              800    // released pedal 1, meter (setup() outputs this first)
#define REL2_MV              1598   // released pedal 2, meter
#define REL1_ADC             MV_TO_ADC(REL1_MV)   // = 165 with 4.97 V (learned idle starts here)
#define REL2_ADC             MV_TO_ADC(REL2_MV)   // = 329

// ---- output limits (pedal_limits.h, 2026-11-23) ----------------------------------------
// A1: fixed floors = measured released pedal - 40 mV, in every state. A low floor is safer than a
//     high one: a floor above the real released pedal would hold the throttle slightly open.
// A3: the two outputs stay OUT_DIFF_MV apart at the top: output 2 can give OUT2_MAX_MV at most
//     (OUT2_TAB last point), so output 1 is capped at OUT2_MAX_MV - OUT_DIFF_MV = 3548 mV (~97 %).
//     Cruise: output 2 = output 1 + OUT_DIFF_MV. Pass-through: both real sensors, floors and caps only.
// 固定下限 = 實測放開值 − 40 mV；兩路差 0.8 V（常數）；輸出 1 上限 3548 mV，油門最大約 97%。
#define OUT_FLOOR1_MV        760    // meter released 800 - 40
#define OUT_FLOOR2_MV        1558   // meter released 1598 - 40
// The floors are command values. PWM duty is a whole number, so the real output can be a little
// under the command: accepted up to OUT_FLOOR_PWM_TOL_MV under the floor (2026-11-23; review 3e:
// duty 67 / 110 give ~752.7 / 1557.0 mV from the table, 7.3 / 1.0 mV under).
// 下限是命令值；PWM duty 取整數，實際輸出最多可比下限低 10 mV（2026-11-23）。
#define OUT_FLOOR_PWM_TOL_MV 10
#define OUT_DIFF_MV          800    // constant output 2 - output 1 (measured 0.795-0.801 V)
#define OUT2_MAX_MV          4348   // = OUT2_TAB last point
// Learned idle / top for cruise (ADC, pedal 1): only inside these windows, only after
// LEARN_STABLE_MS of pedal 1 within LEARN_STABLE_ADC and pedal 2 - pedal 1 within
// PEDAL_DIFF_ADC +- LEARN_DIFF_TOL_ADC. One odd sample changes nothing.
#define LEARN_IDLE_MIN_ADC   MV_TO_ADC_UP(OUT_FLOOR1_MV)  // first count >= the floor (157 = 763 mV): idle may go down to here, never lower
#define LEARN_TOP_MAX_ADC    MV_TO_ADC(3720)   // 3.72 V = 766: top may go up to here (meter floor 3.620 V)
#define LEARN_STABLE_MS      100
#define LEARN_STABLE_ADC     4      // ~20 mV
#define LEARN_DIFF_TOL_ADC   30     // +-0.15 V

// ---- Toyota cruise stalk, 4 buttons on one wire (A3 <- J1-21, external 1K pull-up to 5V)
// Measured on the Town Ace 2026-11-19: ON/OFF 1, RES 198, SET 396, CANCEL 621, released 1023.
// Thresholds = half way between neighbours. 2026-11-26: stays 1K (2.2K was considered, not fitted).
// 定速桿上拉維持 1K（2026-11-19 車上實測）；門檻 = 相鄰兩鍵的中間值。
#define BTN_ONOFF_MAX_ADC    99     // 0..99     ON/OFF   (0 ohm)
#define BTN_RES_MAX_ADC      297    // 100..297  RES/RES+ (240 ohm)
#define BTN_SET_MAX_ADC      508    // 298..508  SET/SET- (630 ohm)
#define BTN_CANCEL_MAX_ADC   822    // 509..822  CANCEL   (1.54 kohm); above = released
#define BTN_DEBOUNCE_MS      50     // a button must be stable this long

// ---- brake (12V stop-lamp line on J1-19, divider 10K/4.7K -> x0.32) --------------
// 200 ADC ~= 0.98 V at pin ~= 3.1 V on the line. Measured: pressed 13.9-14.0 V, released < 0.2 V.
#define BRAKE_ON_ADC         200

// ---- which brake signal cancels cruise (2026-11-30) ---------------------------
// 0 = A6 stop-lamp wire only (before 2026-11-30)
// 1 = CAN 0x0A1 byte 0 bit 5 only (2026-11-30: no A6). Verified 2026-11-19 on the car: follows
//     the wire 18-31 ms later, no mismatch. If 0x0A1 stops, the 100 ms timeout -> FAULT anyway.
// 2 = either one (A6 OR CAN)
// A6 is still read and shown on Serial (brk_wire) in every mode.
// 0 = 只用 A6 煞車燈線；1 = 只用 CAN 煞車位元（2026-11-30）；2 = 任一個。
#define BRAKE_SOURCE         1
#if BRAKE_SOURCE < 0 || BRAKE_SOURCE > 2
#error "BRAKE_SOURCE must be 0, 1 or 2"
#endif

// ---- Town Ace cruise rules (2026-11-20) ---------------------------------------
// 2026-11-26: range 20..140 km/h (was 40..110). Cancel 5 km/h under the minimum, as before.
// 定速範圍 20–140 km/h（原本 40–110）；低於 15 km/h 取消（跟原本一樣比下限低 5 km/h）。
#define CRUISE_SET_MIN_KPH   20     // SET / RES allowed from this speed
#define CRUISE_SET_MAX_KPH   140    // ... up to this speed (set speed also limited)
#define CRUISE_CANCEL_KPH    15     // below this -> cancel to READY
#define CRUISE_STEP_KPH      2      // SET- / RES+ step
#define BTN_REPEAT_MS        500    // SET- / RES+ held: one step every 500 ms
#define GEAR_LOST_MS         300    // gear not D/2/L this long -> cancel (shift gap ~0.1 s)
#define CAN_SPEED_TIMEOUT_MS 100    // no 0x0A1 this long -> FAULT
#define PID_PERIOD_MS        100    // PID sample time (speed from CAN, km/h)
// 1 = read PCM 5V on A2 (needs R39) and FAULT when it is low. 0 = not measured (R38 / R39 removed
// 2026-11-23): A2 is not read, the check always passes and 0x5A6 PCM5V_OK is sent as 1.
// 1 = A2 量 PCM 5V（要有 R39）；0 = 不量（R38、R39 已拔），檢查永遠通過、0x5A6 PCM5V_OK 送 1。
#define PCM5V_SENSE          0
#define PCM5V_MIN_ADC        1000   // A2 below this = PCM 5V missing -> FAULT (PCM5V_SENSE 1 only)
#define CAN_SLOW_TIMEOUT_MS  1000   // no 0x20C (31 Hz) or 0x384 (10 Hz) this long -> FAULT
#define FAULT_DEBOUNCE_MS    100    // PCM 5V / pedal problem must last this long -> FAULT

// ---- pedal sensor plausibility (Town Ace: in2 = in1 + 0.80 V, meter 2026-11-23) -----
// 0.80 V of 4.97 V = 165 ADC (11-19 ADC: released 162/325, floor 745/909 -> 163/164)
#define PEDAL_DIFF_ADC       MV_TO_ADC(800)    // expected p2 - p1 (0.800 V, meter 2026-11-23)
#define PEDAL_DIFF_TOL_ADC   60     // +-0.29 V allowed; outside -> FAULT
#define TX_1A6_PERIOD_MS     20     // 0x1A6 SCM_BUTTONS, 50 Hz
#define TX_5A6_PERIOD_MS     50     // 0x5A6 PEDAL_VOLTS and 0x5A7 PEDAL_DEBUG, 20 Hz each, alternating every 25 ms (TX buffer 1, lower priority than 0x1A6)

// ---- LEDs (D4 READY, D7 CRUISE) ----------------------------------------------------
#define LED_FAST_MS          100    // FAULT: READY LED toggles every 100 ms
#define LED_SLOW_MS          500    // OVERRIDE: CRUISE LED toggles every 500 ms

// ---- PID (Town Ace). Every PID_PERIOD_MS (100 ms), output in pedal ADC:
//   out += PID_KI * (set - speed)  -  PID_KP * (speed - speed 100 ms ago)
// Starting values, NOT tuned on the car yet (old ones were for speed pulses per 500 ms):
//   KI 0.5 -> 5 km/h too slow adds 2.5 ADC per 100 ms (25 ADC/s, ~0.4 %/100 ms of the pedal)
//   KP 20  -> speeding up 0.18 km/h in 100 ms (0.5 m/s^2) takes back 3.6 ADC
#define PID_KP               20.0f
#define PID_KI               0.5f

// ---- throttle rate limit (2026-11-20), part of the pedal range per PID step (100 ms)
// Up is in 0.1 % steps (per mille): 2026-11-26, throttle came back too hard after a
// downhill, so up 1 % -> 0.5 %. Town Ace range 583 ADC: up 0.5 % = 3 ADC (idle -> 36 %
// flat-road throttle in about 7 s, -> 60 % in about 12 s), down 4 % = 23 ADC (60 % -> idle
// in about 1.5 s). Cancel is NOT rate limited. The override RECOVER ramp is separate.
#define RATE_UP_PERMIL       5      // 5 = 0.5 % per 100 ms (5 %/s); was 10 (1 %)
#define RATE_DOWN_PCT        4

// ---- driver presses the accelerator while cruising (2026-11-20) -----------------
//  OVERRIDE: pedal > cruise output + CRUISE_HYST_PCT  -> output = pedal (driver wins)
//  COAST   : driver lets go (pedal <= the cruise output before the override)
//            -> output = pedal (0 % when fully released), the van coasts
//  RECOVER : speed < set - RESUME_BELOW_KPH -> ramp RATE_RECOVER_PCT per 100 ms back to
//            the cruise output before the override, then normal PID (+0.5 % / -4 %)
#define CRUISE_HYST_PCT      3      // 3 % of the pedal range = 17 ADC on the Town Ace
#define DRIVER_DEADBAND_PCT  12     // pedal below idle + 12 % (70 ADC) = foot only resting, not counted
                                    // while cruising (2026-11-20)
#define RESUME_BELOW_KPH     1.0f   // coast until speed < set - 1 km/h
#define RATE_RECOVER_PCT     3      // +3 % per 100 ms back to the old cruise output

// ---- pedal limits -------------------------------------------------------------------
#define P1_MIN_INIT          REL1_ADC // learned idle starts here, goes down to LEARN_IDLE_MIN_ADC at most
#define P1_MAX_INIT          MV_TO_ADC(3620)   // = 745: learned max starts here, goes up to LEARN_TOP_MAX_ADC at most (meter floor 3.620 V)
#define P1_IGNORE_BELOW      12     // readings below this are "no sensor" (original 3*4)
#define CRUISE_MAX_PCT       60     // cruise throttle limit: idle + 60 % of (floor - idle)
                                    // Town Ace: 162 + 0.60 * 583 = 511 ADC = 2.48 V (2026-11-20).
                                    // Flat highway needs ~36 % at 90-100 km/h and ~39 % at 100-110
                                    // (2026-09 capture); 60 % leaves room for hills and load.

// ---- pedal 2: out2 = out1 + offset learned at idle, slope fixed 1.0 (2026-11-20) ----
//      offset must be PEDAL_DIFF_ADC +- PEDAL_DIFF_TOL_ADC, else no cruise
#define IDLE_BAND            8      // p1 within min + this = pedal released

// ---- relay LS1 ------------------------------------------------------------------------
// Relay is held ON from outside (J1-7 grounded in the harness). D6 only reads it.
// 1 = do not allow cruise when the relay is not ON (pedal goes straight to PCM).
#define REQUIRE_RELAY_ON     1

// ---- watchdog ---------------------------------------------------------------------------
// The relay is always ON, so if the MCU hangs the output would freeze.
// Watchdog resets the MCU -> pins go to input -> outputs drop to 0 V.
// Old-bootloader Nano clones loop after a WDT reset: then burn Optiboot.
// Interrupt + reset mode, 125 ms each stage (WDP1|WDP0, "WDTO_120MS"; 2026-11-23: 125 + 125 ms):
// a hang leaves the reset-cause mark after ~125 ms and resets after ~250 ms. Until then the outputs
// keep the last command. The WDT oscillator is not exact: measure on the board (review 3c).
// 先 125 ms 留記號、再 125 ms 重開（共約 250 ms，2026-11-23 決定），卡住期間輸出維持最後的值。
#define USE_WDT              1

// ---- debug ------------------------------------------------------------------------------
#define SERIAL_DEBUG         0      // 115200, one line every 500 ms
