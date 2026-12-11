# lowcostPedal_cruise_townace_canbrake

Toyota Town Ace 定速主程式（煞車從 CAN 判斷），跑在 lowcostPedal v0.1 板子的 Arduino Nano（ATmega328P）上。
使用前請先讀最上層 [README.md](../../README.md) 的安全警告。

改自 drcat 的 [cruiseControl](https://github.com/dkotin/cruiseControl)（nolcd.ino，Apache-2.0），見 [LICENSE](LICENSE) 與最上層的 [NOTICE](../../NOTICE)。

## 檔案

| 檔案 | 內容 |
|---|---|
| `lowcostPedal_cruise_townace_canbrake.ino` | 主程式：狀態（OFF／READY／CRUISE／FAULT）、輸出、CAN 收送、看門狗 |
| `config.h` | 所有參數：煞車來源、車速範圍、PID、加減油速率、輸出上下限、逾時、CAN 送出開關 |
| `board.cpp` / `board.h` | 腳位、PWM、計時（`board_ms()`，開始後不用 `millis()`／`delay()`） |
| `cruise_ctrl.cpp` / `.h` | PID 定速、駕駛踩油門（OVERRIDE）、滑行與回升 |
| `cruise_checks.cpp` / `.h` | 解除（回到 READY）與故障（FAULT）的規則，每條都寫了原因 |
| `stalk.cpp` / `.h` | 4 鍵定速撥桿（ON/OFF、SET、RES、CANCEL） |
| `pedal_limits.h` | 輸出上下限、在安全範圍內學習踏板放開與踩到底的值 |
| `townace_can.cpp` / `.h` | 讀車上 CAN：車速、檔位、煞車、手煞車，含逾時 |
| `scm_buttons.h` | 送出的狀態訊息（定速狀態、設定速度、按鍵），HUD 也讀它 |
| `pedal_volts.h` / `pedal_debug.h` | 除錯訊息：電壓、狀態、原因、重開原因 |
| `mcp2515_min.cpp` / `.h` | MCP2515 CAN 晶片的精簡驅動 |

## 安全設計

- 踏板輸出永遠不送 0 V：開機第一件事就輸出踏板放開的電壓，任何狀態都不低於固定下限。
- 兩路輸出固定差 0.8 V，跟原廠踏板一樣，ECU 不會報故障。
- 駕駛的腳永遠優先：踩得比定速深就用駕駛的值。
- 踩煞車（從 CAN 判斷）、換檔、拉手煞車、車速低於 15 km/h、按 CANCEL 都會解除定速。
- CAN 斷線或踏板訊號不合理時進入 FAULT，只照抄駕駛的踏板。
- 看門狗：程式卡住約 250 ms 就重開。
- 實體總開關關掉時，原廠踏板直接接到 ECU，跟原廠一樣。

## 編譯

Arduino IDE：板子選 **Arduino Nano**，處理器選 **ATmega328P**（燒錄失敗時改選 Old Bootloader）。

arduino-cli：

```bash
arduino-cli compile --fqbn arduino:avr:nano:cpu=atmega328 firmware/lowcostPedal_cruise_townace_canbrake
```

不需要額外的函式庫。

## 煞車來源（`config.h` 的 `BRAKE_SOURCE`）

| 設定 | 用哪個煞車訊號 |
|---|---|
| `0` | 只用 J1-19 煞車燈線 |
| `1`（預設） | 只用 CAN 煞車位元，J1-19 不用接。實測比煞車燈線晚 18–31 ms；CAN 斷 100 ms 就進 FAULT |
| `2` | 兩個任一個 |

> [!WARNING]
> 設成 `0` 時一定要接 J1-19，否則踩煞車不會解除定速。

## CAN 送出開關（`config.h`）

| 設定 | 作用 |
|---|---|
| `CAN_SEND_1A6 1` | 每 20 ms 送出狀態訊息（HUD 需要）；0 = 不送 |
| `CAN_SEND_DEBUG 1` | 另外送出除錯訊息（電壓、狀態）；0 = 不送 |

兩個都設成 0 時，板子在 CAN 上只聽不送。

## ADC 參考電壓

ADC 用 Nano 自己的 5 V（`analogReference(DEFAULT)`），程式用內建 bandgap 量出實際值。
要用車上的 12 V 供電才準；只接 USB 時 Nano 的 5 V 約 4.76 V，讀值會偏差約 4 %。
