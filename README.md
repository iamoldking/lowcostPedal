# lowcostPedal

**English:** Arduino Nano based accelerator-pedal interceptor that adds cruise control to a Toyota Town Ace.
A modified H90S head-up display shows the cruise state. Personal research project: read the safety notice below.

Arduino Nano 油門訊號板，給 Toyota Town Ace 用的自製定速。

> [!WARNING]
> **安全警告**：這塊板子會改變送給引擎電腦的油門訊號。這是個人研究專案，只在空曠場地測試，後果由使用者自行負責。
> 程式僅供參考與學習。

![lowcostPedal v0.1 裝在外殼裡](docs/images/board_in_case.jpg)

PEDAL V0.1（2026-10-21）：中間 Arduino Nano、左邊踏板接頭、右邊定速線組接頭。

同樣內容的網頁版：[`docs/overview.html`](docs/overview.html)（GitHub 不會直接顯示，下載後用瀏覽器開）。

## 方塊圖

![方塊圖](docs/images/block_diagram.svg)

- 繼電器由**實體總開關**控制：關掉時原廠踏板直接接到引擎 ECU，跟原廠一樣。
- 總開關打開時由板子輸出：不定速時照抄駕駛的踏板，定速時才由程式控制。
- 板子從車上 CAN 讀車速、檔位、煞車、手煞車，並送出自己的狀態訊息給 HUD。

## 接腳訊號

![J1 接腳](docs/images/pinout_j1.svg)

![J3 接腳](docs/images/pinout_j3.svg)

只畫接頭的訊號和方向。煞車用 CAN 判斷，J1-19 煞車燈線不用接。

## 定速狀態

```mermaid
stateDiagram-v2
    direction LR
    OFF --> READY: ON
    READY --> OFF: OFF
    READY --> CRUISE: SET / RES（≥ 20 km/h）
    CRUISE --> READY: 煞車、換檔、手煞車、< 15 km/h、CANCEL
    CRUISE --> OVERRIDE: 駕駛踩得比定速深
    OVERRIDE --> CRUISE: 放開油門
    READY --> FAULT: CAN 斷線、踏板訊號不合理
    FAULT --> OFF: ON/OFF
    READY: READY 待命
    CRUISE: CRUISE 定速
    OVERRIDE: OVERRIDE 駕駛踩油門
    FAULT: FAULT 故障
```

- 駕駛的腳永遠優先：踩得比定速深就由駕駛控制，放開後回到設定車速。
- FAULT 時板子只照抄駕駛的踏板，不會自己加油。

## HUD 顯示器

![HUD 把車速投影在前擋](docs/images/hud_on_windshield.jpg)

市售 H90S 抬頭顯示器，換上 STM32 重寫程式，當作定速的顯示器。電源由板子供應，資料從 CAN 收板子送出的狀態和車速。已經在車上接 CAN 實測，讀得到板子的資料。

### 板子和 HUD 怎麼互動

```mermaid
sequenceDiagram
    participant D as 駕駛
    participant P as lowcostPedal 板子
    participant H as HUD
    Note over D,H: ① 設定定速
    D->>P: 撥 SET（車速 ≥ 20 km/h）
    Note over P: 記住車速 → CRUISE，接管油門
    P->>H: 狀態：CRUISE、設定速度
    Note over H: 嗶一聲 · 設定速度閃 3.5 秒 · 杯子恆亮
    Note over D,H: ② 駕駛踩油門超車
    D->>P: 踩得比定速深
    Note over P: OVERRIDE：駕駛的腳優先
    P->>H: 狀態：OVERRIDE
    Note over H: 杯子慢閃（不出聲）
    D->>P: 放開油門 → 回到設定車速
    Note over D,H: ③ 踩煞車解除
    D->>P: 踩煞車（或 CANCEL）
    Note over P: 回到 READY，油門交還駕駛
    P->>H: 狀態：READY
    Note over H: 嗶兩聲 · 杯子熄 · 繼續顯示車速
    Note over D,H: ④ 隨時
    P->>H: 車速、總開關（定期送）
```

板子是唯一做決定的一方，HUD 只負責顯示和出聲，不會送任何指令回板子。每個訊息都檢查長度、checksum、計數器，太久沒更新就當作沒有資料。

### HUD 顯示規則

| 情況 | 顯示 | 聲音 |
|---|---|---|
| 平常行駛 | 目前車速 | — |
| 按 SET / RES | 設定速度閃 3.5 秒 | — |
| 進入定速 | 杯子圖示恆亮 | 嗶一聲（上升音） |
| 駕駛踩油門（OVERRIDE） | 杯子慢閃 | 不出聲 |
| 解除定速（煞車、CANCEL…） | 杯子熄 | 嗶兩聲（低音） |
| 板子訊息 500 ms 沒收到 | `---`，定速圖示熄 | — |
| CAN 安靜 30 秒（熄火） | 熄燈省電 | — |

## 實驗數據

### 1. PWM 與輸出電壓（2026-11-22 實驗桌）

![PWM duty 與輸出電壓](docs/images/chart_pwm_output.svg)

PWM 經濾波變成電壓。低段不是直線，所以程式用實測的 duty → 電壓查表，不用公式。輸出最高 4.35 V。

### 2. 板子讀回的電壓 vs 電表（2026-11-22 實驗桌）

![ADC 與電表的差](docs/images/chart_adc_vs_meter.svg)

6 個電壓點、兩路輸出，ADC 和電表差都在 ±11 mV 以內。

### 3. 原廠踏板兩路感測器（2026-11-23 Town Ace 實車量測）

![踏板兩路感測器電壓](docs/images/chart_pedal_sensors.svg)

兩路感測器從放開到踩到底都差 0.8 V。板子輸出 2 最高 4.348 V，所以板子輸出時最多約到踏板行程 97 %，並保持 0.8 V 差，ECU 不會報故障。

### 4. 校正前後

| 項目 | 之前 | 之後 | 備註 |
|---|---|---|---|
| 輸出誤差（踏板放開） | +0.09 V | ≤ 0.01 V | 改用實測查表 |
| ADC 讀值 vs 電表 | — | ±0.011 V | 6 點 |
| PCM 5V 量測 | +0.06 V | ±0.002 V | 電表校正 bandgap |
| 放開時板子輸出 vs 原踏板 | — | +7 / −18 mV | 切換時不跳動 |
| 輸出最高 | — | 4.35 V | 硬體上限 |
| 發動後故障燈 | 亮 | 不亮 | 踩油門也不亮 |

## 主要參數

| 項目 | 數值 | 說明 |
|---|---|---|
| 設定車速 | 20–140 km/h | 待命時 SET 用目前車速、RES 回到上次車速；定速中 SET −2、RES +2 km/h（按住每 0.5 秒一次） |
| 自動取消 | < 15 km/h | 煞車（從 CAN 判斷）、換檔（離開 D/2/L 超過 0.3 秒）、手煞車、CANCEL 也會取消 |
| 控制週期 | 100 ms | PID 依 CAN 車速 |
| 定速油門上限 | 60 % | 程式自己最多給到這裡；駕駛踩油門不受限制 |
| 加油速率 | +0.5 % / 100 ms | 下坡後不會猛衝 |
| 收油速率 | −4 % / 100 ms | 收油比加油快 |
| 駕駛放開油門後回升 | +3 % / 100 ms | 車速低於設定 1 km/h 才開始回升 |
| CAN 逾時 | 車速 100 ms、檔位和手煞車 1 秒 | 超過就進 FAULT |

% 都是指踏板全行程的比例。

全部參數在 [`config.h`](firmware/lowcostPedal_cruise_townace_canbrake/config.h)。

## 程式

| 資料夾 | 內容 |
|---|---|
| [`firmware/lowcostPedal_cruise_townace_canbrake/`](firmware/lowcostPedal_cruise_townace_canbrake/) | 定速主程式（Arduino Nano，ATmega328P），煞車從 CAN 判斷 |

編譯（Arduino IDE 或 arduino-cli，板子選 Arduino Nano）：

```bash
arduino-cli compile --fqbn arduino:avr:nano:cpu=atmega328 firmware/lowcostPedal_cruise_townace_canbrake
```

## 授權

Apache-2.0，見 [LICENSE](LICENSE)。定速程式改自 drcat 的 [cruiseControl](https://github.com/dkotin/cruiseControl)（Apache-2.0），來源聲明見 [NOTICE](NOTICE)。
