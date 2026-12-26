# NoModem ETWS 緊急災害速報受信・OLED / ブザー・ATOM Lite Wi-Fi / Home Assistant 連携 配線・設定・ビルド手順

> **クイックスタートをお探しの方へ:** 基本的な組み立て・ビルド・書き込み・動作確認は [README.md](../README.md) だけで完結します。本ドキュメントは、Kconfig 全項目・USB-C 給電 1 本化手順・案A（単体時分割 Wi-Fi 参考手順）まで含めた詳細リファレンスです。

本ドキュメントは、`NoModem-ETWS` に実装された日本の緊急災害速報（ETWS / CMAS: Paging `P-RNTI`, `SIB10`, `SIB11`, `SIB12`）受信システムの **2台分離構成（推奨：案B）** — および従来の単体構成（案A）— に関する技術仕様・電波法／技適上の注意点・ブレッドボード不要（U006）配線手順・ビルド手順・動作確認手順をまとめたものです。

> **⚠️ 電波法・技適に関する重要注意（同梱純正 FPC アンテナ必須）**
> `apps/cell_scan` はリンク後チェック（`apps/cell_scan/no_tx.cmake`）により `esp_sdr_dac_*` / `esp_sdr_tx_*` / `lte20_ul_*` 等の **LTE 送信シンボルを含まない受信専用設計** ですが、`esp_sdr_init()`（`components/esp_sdr/src/esp_sdr.c`）は起動時に `esp_phy_enable(PHY_MODEM_WIFI)` を呼び出し、`components/lte_netif/sdkconfig.lte` で `CONFIG_ESP_PHY_RF_CAL_FULL=y` が指定されています。
> そのため **Wi-Fi 送信機能を無効にした状態（案B）であっても、起動時のフル RF キャリブレーションで 2.4 GHz 帯の信号が放射される可能性があります。**
> **Seeed Studio XIAO ESP32S3 Plus には、技適範囲内である同梱純正 FPC アンテナ（ペラペラアンテナ）をそのまま装着してください。** 無印 XIAO ESP32C3/S3 向け 2.4 GHz ロッドアンテナは使用しないでください。

---

## 1. 推奨アーキテクチャ（案B：2台分離構成）と機材役割

```text
[商用 4G LTE 基地局]
        │  (同梱純正 FPC アンテナで連続受信 / 起動時 RF Cal も技適内)
        ▼
[Seeed Studio XIAO ESP32S3 Plus]  (apps/cell_scan)
  ├─ ETWS デコード (Paging / SIB10 / SIB11 / SIB12)
  ├─ SH1107 OLED (U119) 表示       ── U006 経由 I2C (D4/GPIO5, D5/GPIO6)
  ├─ M5STACK-U132 警報ブザー吹鳴   ── D3 (GPIO4) LEDC PWM
  ├─ D6 (GPIO43) 3.3V UART 115200 ── NDJSON 1行送信 (Wi-Fi 切り替え停止なし！)
  └─ D7 (GPIO44) リモート ACK 入力 ◄── G32 (白) 500 ms LOW (解除) / 120 ms PONG
        │  (D6→G26、G32→D7 と GND のみ。5V 接続禁止！)
        ▼
[M5Stack ATOM Lite]               (apps/atom_lite_bridge)
  ├─ Grove G26(黄) Serial2 RX で NDJSON 受信 / G32(白) へ 500 ms ACK・120 ms PONG 出力
  ├─ Wi-Fi STA 常時接続 (内蔵アンテナ) ＋ NTP 時刻同期 (ntp.nict.jp / JST)
  ├─ SIB10 1.5s グレース待機・重複抑止・夜間時間帯ルール判定 (例: 18:00〜08:00 / 昼間スキップ 08:00〜18:00)
  ├─ Home Assistant REST API POST  ── 夜間のみ照明 ON 等
  └─ (任意) url2 Webhook POST      ──► [M5Stack Core 2] (apps/core2_etws_monitor)
                                         Wi-Fi 経由で常時アラート表示・音声通知（配線不要）
```

| 機材 | 搭載チップ / 仕様 | 役割・使用可否 | 技術的根拠・備考 |
|---|---|---|---|
| **Seeed Studio XIAO ESP32S3 Plus**（＋**同梱純正 FPC アンテナ**） | ESP32-S3R8（LX7 デュアルコア 240 MHz、8 MB OPI PSRAM、16 MB Flash） | **メイン LTE 受信機（必須）** | NoModem LTE 受信・ETWS 解析・OLED 表示・U132 ブザー・UART 送信のみ担当。`CONFIG_ETWS_API_ENABLE=n`（既定）のため受信中は Wi-Fi で中断しません。 |
| **M5Stack Unit OLED（U119 / SH1107）** | 128×64 モノクロ OLED、I2C `0x3C`、Grove HY2.0-4P | **メイン表示器（必須推奨）** | U006 経由で接続。通常時は LTE 波形メーター、受信時は緊急速報バナー・本文・`UART:TX` を表示。未接続でもヘッドレス動作します。 |
| **M5STACK-U132** | パッシブブザー（SS8050 + 1 kΩ + フライバックダイオード、5 V ピーク約 86 mA、4 kHz 共振） | **メイン警報ブザー（必須）** | 電源（赤・黒）のみ U006 から借り、**信号（黄 `SIG`）は XIAO `D3 (GPIO4)` へ単独直結**。**DC HIGH 禁止・U006 直挿し禁止。** |
| **M5Stack Unit HUB（U006）** | パッシブ 1→3 並列分岐ハブ（HY2.0-4P × 4、内部チップなし） | **電源・I2C 分配（ブレッドボード代替）** | ポート0: XIAO、ポート1: OLED、ポート2: U132 電源のみ、ポート3: ATOM Lite GND のみ。 |
| **M5Stack ATOM Lite**（JJY 基板から取り外し） | ESP32-PICO-D4（LX6、内蔵 2.4 GHz アンテナ、SK6812 LED、ボタン） | **Wi-Fi / Home Assistant ブリッジ（案B 推奨）** | LX6 のため NoModem SDR 本体は不可。代わりに常時 Wi-Fi＋NTP＋夜間判定＋HA API 呼び出しを専任。 |
| **M5Stack Core 2** | ESP32-D0WDQ6-V3（LX6、2" LCD、I2S スピーカー） | **任意の大型画面・音声端末** | LX6 のため NoModem SDR 本体は不可。ATOM Lite の `url2` 経由の **Wi-Fi 連携（配線不要）** を推奨。有線 UART も可。 |
| **2.4 GHz ロッドアンテナ**（無印 C3/S3 用） | 外部アンテナ | **本構成では未使用** | XIAO ESP32S3 Plus 起動時の 2.4 GHz RF Cal に備え、同梱純正 FPC アンテナを使用してください。 |
| **JJY アンテナ基板** | 長波（40/60 kHz）用 | **本構成では未使用** | LTE / ETWS 受信には不要。ATOM Lite を外して単体利用します。 |

---

## 2. ブレッドボード不要の配線手順（U006 ＋ Grove–デュポン変換ケーブル）

![NoModem ETWS 案B（U006＋ATOM Lite・ブレッドボード不要）実写風配線イメージ](img/etws_wiring_u006_atom.png)

> *※上図は AI 生成ベースの実写風イメージです。通電前には必ず下記のケーブル表および XIAO 裏面シルク印字（`5V`, `GND`, `D3`, `D4`, `D5`, `D6`）で実配線を確認してください。ブレッドボードを使う場合の旧イメージは [etws_wiring_photo.png](img/etws_wiring_photo.png) を参照できます。*

### 2.1 ⚠️ 通電前に必ず守ること（破損防止）

1. **U132（ブザー）を通常 Grove ケーブルで U006 に直挿ししない**
   - U006 は全 4 ポートが完全並列です。U132 を直挿しすると OLED の `SDA`（4.7 kΩ プルアップで待機中 HIGH 3.3 V）と `SIG` が直結し、**ブザーコイルが過熱・破損**します。
2. **オス端子（露出したピン）の空き配線は必ずテープで絶縁**
   - U006 ポート2 の **黄・白**、ポート3 の **赤 (`5V`)・黄・白** は剥き出しのオスピンのため、必ずビニールテープ等で絶縁してください。
3. **2台それぞれの USB 給電時、`5V` ライン同士を絶対に接続しない**
   - XIAO と ATOM Lite（または Core 2）をそれぞれ USB-C で給電する場合、接続してよいのは **`GND` と 3.3 V 信号線（`D6 -> G26` UART、`G32 -> D7` リモート ACK）のみ** です。赤線（`5V`）は絶対に繋がないでください。
4. **`D2 (GPIO3)` を使わない**
   - JTAG ストラッピングピンのため、ブザーは `D3 (GPIO4)` を使用します。

### 2.2 ケーブル別の配線一覧（M5STACK-A096 各5本セットの範囲で完結）

使用本数：Grove–デュポン（**メス**）× 3本、Grove–デュポン（**オス**）× 2本、通常 Grove ケーブル × 1本。

| 接続区間 | 使うケーブル | 黒 (`GND`) | 赤 (`5V`) | 黄 (`SDA`/`SIG`/`RX`) | 白 (`SCL`/`NC`) |
|---|---|---|---|---|---|
| **XIAO ↔ U006 ポート0** | メス #1 | XIAO `GND` | XIAO `5V` | XIAO `D4 (GPIO5)` | XIAO `D5 (GPIO6)` |
| **U006 ポート1 ↔ OLED (U119)** | 通常 Grove | そのまま直結 | そのまま直結 | そのまま直結 (`SDA`) | そのまま直結 (`SCL`) |
| **U006 ポート2 出力側** | オス #1 | メス#2 の黒へ | メス#2 の赤へ | **× 未接続・絶縁** | **× 未接続・絶縁** |
| **U132（ブザー）側** | メス #2 | オス#1 の黒へ | オス#1 の赤へ | **XIAO `D3 (GPIO4)` へ直結** | **× 未接続・絶縁 (`NC`)** |
| **U006 ポート3 出力側** | オス #2 | メス#3 の黒へ | **× 未接続・絶縁（厳守）** | **× 未接続・絶縁** | **× 未接続・絶縁** |
| **ATOM Lite Grove 側** | メス #3 | オス#2 の黒へ | **× 未接続・絶縁（厳守）** | **XIAO `D6 (GPIO43)` へ直結** (`G26` RX) | **XIAO `D7 (GPIO44)` へ直結** (`G32` ACK 出力) |

> **現在の写真（Core 2 仮結線）からの切り替え手順**
> 写真の左端にある Grove プラグを **Core 2 から抜いて ATOM Lite の Grove ポートに挿し替えるだけ** で案B の物理結線になります（その際、緑テープ内部で **①Core 2/ATOM Lite の赤 `5V` が切り離されていること** と、**②U132 の黄 `SIG` が U006 の黄線ではなく XIAO `D3` に単独接続されていること** の 2 点を必ずご確認ください）。
> *XIAO と ATOM Lite のそれぞれに USB-C ケーブルで給電してください（XIAO 合計ピーク約 390 mA、ATOM Lite は別系統 5 V）。*

### 2.3 XIAO 内蔵ボタン（`BOOT` / `GPIO0`）の操作

- **短押し（1 秒未満）**：U132 ブザー停止（強制 `LOW`）・OLED アラート解除・ATOM Lite へ `ack` 送信（赤 LED 消灯）。
- **長押し（2 秒以上）**：模擬地震速報（`ETWS_SIM_EARTHQUAKE`）を発火（PC なしでも一気通貫テスト可能）。

### 2.4 常設運用時に USB-C 給電を 1 本にまとめる方法

ATOM Lite の Wi-Fi / Home Assistant 設定が完了して PC との USB シリアル接続が不要になったあとは、**XIAO ESP32S3 Plus の USB-C ポート 1 本でシステム全体に給電** できます（合計消費電流の目安：待機時 約 210〜250 mA、Wi-Fi 送信ピーク時 約 420〜450 mA）。

1. **先に ATOM Lite から USB-C ケーブルを抜きます。**
2. 絶縁していた **U006 ポート3 の赤（`5V` オス）** と **ATOM Lite Grove の赤（`5V` メス）** を接続します（U006 の黄・白は引き続き未接続＆絶縁）。
3. 給電は **XIAO 側の USB-C ポート 1 本のみ** に接続します（500 mA 以上供給できる USB アダプタ／ケーブル推奨）。

> **⚠️ 絶対厳守：赤線（`5V`）を繋いだまま両方の USB-C を同時に挿さないでください**
> XIAO ESP32S3 Plus・ATOM Lite のどちらも `5V` バスに逆流防止ダイオードを備えていません。**ATOM Lite にファームウェアを書き換えたり PC へ接続するときは、必ず先に U006 ポート3 ↔ ATOM Lite 間の赤線（`5V`）を抜いてください。**

---

## 3. ビルド・書き込み手順（Linux / macOS）

### 3.1 XIAO ESP32S3 Plus（LTE 受信機：`ESP-IDF v6.1.1`）

```sh
# ESP-IDF v6.1.1 環境を有効化（例: . "$HOME/esp/esp-idf/export.sh"）
. "$IDF_PATH/export.sh"
cd apps/cell_scan
idf.py set-target esp32s3
idf.py build
idf.py -p /dev/ttyACM0 flash monitor      # Linux 例
# idf.py -p /dev/cu.usbmodem101 flash monitor  # macOS 例
```

案B 関連の主な Kconfig（`idf.py menuconfig` → `cell_scan -> ETWS Disaster Alert & Home Assistant Integration`）：

| Kconfig | 既定値 | 説明 |
|---|---|---|
| `CONFIG_ETWS_MONITOR_ENABLE` | `y` | 起動 2 秒後に自動ロック＆ETWS 監視を開始（キー入力で `lte>` シェル）。 |
| `CONFIG_ETWS_BOOT_LOCK_MODE` | `AUTOSCAN` | 起動時モード（`AUTOSCAN` = 日本バンド自動スキャン＋NVS 保存、`FIXED` = `ETWS_AUTOLOCK_KHZ` 固定ロック）。 |
| `CONFIG_ETWS_AUTOLOCK_KHZ` | `2550600` | 自動ロック中心周波数（kHz）。例：`2550600` = SoftBank Band 41 2550.6 MHz。`0` でシェル直行（`AUTOSCAN` 時はフォールバック無効）。 |
| `CONFIG_ETWS_BUZZER_GPIO` / `MAX_SEC` | `4` / `30` | M5STACK-U132 `SIG` GPIO（`D3`）および連続吹鳴の安全上限秒数（30 秒）。 |
| `CONFIG_ETWS_BUZZER_DEFAULT_VOL` | `3` | ブザー既定音量（`1..10`、`3` = Duty 2.5% のマイルドな室内向け音量、`10` = Duty 50% 最大）。CLI で NVS 保存可。 |
| `CONFIG_ETWS_REMOTE_ACK_GPIO` | `44` | ATOM Lite `G32` からのリモート ACK 入力 GPIO（`44` = XIAO `D7`、`-1` で無効）。 |
| `CONFIG_ETWS_UART_ENABLE` | `y` | 外部 UART NDJSON ブリッジ出力を有効化。 |
| `CONFIG_ETWS_UART_TX_GPIO` | `43` | 出力 GPIO（`43` = XIAO `D6`、`-1` で無効）。 |
| `CONFIG_ETWS_UART_BAUD` | `115200` | ボーレート（8N1、IRAM サイクル精密タイミング、1 バイトあたり割込マスク約 86.8 µs）。 |
| `CONFIG_ETWS_RULE_START_MIN` / `END_MIN` | `1080` / `480` | 夜間時間帯ウィンドウ（`1080` = `18:00` 〜 `480` = `08:00` JST、`TZ_OFFSET_MIN=540`）。 |
| `CONFIG_ETWS_API_ENABLE` | `n` | XIAO 単体での Wi-Fi API 呼び出し（案B では `n` のまま維持）。 |

> *※ `no_tx.cmake`（LTE 送信シンボル 0 件検証）および `radio_guard.ld`（内部 SRAM ダンプバンク保護）がビルド時に自動実行されます。*

### 3.2 M5Stack ATOM Lite（Wi-Fi / Home Assistant ブリッジ：`arduino-cli`）

`apps/atom_lite_bridge/atom_lite_bridge.ino` は **外部ライブラリ不要**（Arduino-ESP32 標準ライブラリのみ）です。Grove ポートの **`G26`（黄）を 115200 8N1 Serial2 RX として待ち受け、`G32`（白）を XIAO `D7 (GPIO44)` 向けアクティブ LOW 出力**（本体ボタン短押し／CLI `ack` 時 **500 ms** リモート ACK パルス、XIAO `ping` / `hb` 応答時 **120 ms** PONG パルス）として使用します。

```sh
# リポジトリルート (NoModem-ETWS/) で実行
# M5Stack 公式ボード定義の場合:
arduino-cli compile --fqbn m5stack:esp32:m5stack_atom apps/atom_lite_bridge
arduino-cli upload  --fqbn m5stack:esp32:m5stack_atom -p /dev/cu.usbserial-XXXXXXXX apps/atom_lite_bridge

# Espressif esp32 コアの場合の FQBN 例: esp32:esp32:m5stack-atom
```

書き込み後、シリアルモニタ（115200 bps）を開いて設定を NVS に保存します（パスワード・トークンは `status` 表示時に自動マスク）：

```text
wifi MyHomeSSID MyHomePassword
ha url http://192.168.1.50:8123/api/services/light/turn_on
ha token eyJhbGciOiJIUzI1NiIsInR5cCI6...
ha tpl {"entity_id":"light.living_room"}
window on 18:00 08:00
allow_no_time 0
ha enable 1
status
```

*補足: 既定値は `window on 18:00 08:00`（JST `+09:00`）・`cooldown 30`（30 秒）・`allow_test 1`・`allow_no_time 0` です。夜間ルールを有効にしたまま NTP 未同期でも送信を許可したい場合は `allow_no_time 1`（既定 `0` = 誤動作防止のため待機）、テスト速報 (`0x1103`) をブロックしたい場合は `allow_test 0` を指定します。利用可能な全コマンドは `help`（または `?`）で確認できます。*

- **ATOM Lite の RGB LED（`GPIO27`）状態表示**：
  - 橙点灯：Wi-Fi 接続中 / NTP 待機中
  - 緑点灯：Wi-Fi 接続＆NTP 時刻同期完了（待機中）
  - 水色点滅：XIAO から UART `ping` 受信 OK
  - 赤点滅：ETWS 緊急速報を受信・通知中（本体ボタン短押し、CLI `ack`、または XIAO `BOOT` 短押しで解除。`url2` 単独運用時も解除まで赤点滅）
  - 紫点灯（5 秒）：速報を受信したがポリシールール（昼間時間帯 `OUT_OF_WINDOW` / `COOLDOWN` / `TEST_BLOCKED` / `TIME_UNKNOWN`）により HA 送信をスキップ（`ha enable 0` 等の無効設定では紫点滅しません）

### 3.3 *(任意)* M5Stack Core 2（大型アラート画面・音声端末）

`apps/core2_etws_monitor/core2_etws_monitor.ino`（要 `M5Unified` ライブラリ）の冒頭 `WIFI_SSID` / `WIFI_PASS` を記入して書き込みます。起動後は非同期で Wi-Fi 自動再接続を行い、画面に表示された IP アドレス（例：`http://192.168.1.80/etws`）を ATOM Lite の CLI で登録します：

```text
url2 http://192.168.1.80/etws
```

これで昼夜問わず（照明の夜間ルールとは独立して）Core 2 の 2" 画面とスピーカーにも速報が飛びます（スピーカー鳴動は 30 秒の安全上限で自動停止し、画面表示はタッチ／ボタン A・B・C または `ack` 受信まで保持されます）。

---

## 4. 段階別の動作確認手順

1. **XIAO 単体（OLED＋ブザー・音量／メロディ調整）**：
   ```text
   lte> oled test
   lte> buzzer              # 現在の音量・スタイルを表示
   lte> buzzer vol 3        # 音量変更 (1..10, 既定 3=マイルド, NVS 保存＋1回試聴)
   lte> buzzer style chime  # chime=オリジナル上昇チャイム (既定) / beep=従来ビープ
   lte> buzzer play chime   # 1回試聴 (chime | eqtsunami | beep | tsunami | jalert | test)
   lte> buzzer test         # 2 kHz の短いテスト音を 2 回鳴らして自動停止
   ```
   異常時や即座に止めたい場合は `buzzer mute` または `etws ack` を実行します。
2. **XIAO → ATOM Lite UART 導通テスト**：
   ```text
   lte> etws uart test
   ```
   ATOM Lite のシリアルモニタに `[UART] PING from XIAO OK!` と表示され、LED が水色に点滅すれば結線成功です。
3. **ATOM Lite → Home Assistant 疎通テスト**：
   ATOM Lite 側シリアルモニタで：
   ```text
   test
   ```
   時間帯ルールをバイパスして直ちに Home Assistant API へ POST され、照明が ON になることを確認します。
4. **一気通貫の模擬緊急地震速報テスト**：
   - XIAO で `lte> etws sim eq` を実行（または自動ロック監視中に XIAO `BOOT` ボタンを 2 秒以上長押し）。
   - SH1107 OLED に `!! EARTHQUAKE !! SIM` / `UART:TX` が表示され、U132 が設定スタイル（既定：オリジナル上昇チャイム音・音量 `3/10`）を吹鳴し、`D6` 経由で ATOM Lite へ NDJSON が送信されます。
   - 夜間（18:00〜08:00 JST、昼間スキップ 08:00〜18:00 JST）なら Home Assistant API が呼ばれ、昼間なら `SKIP (OUT_OF_WINDOW)` となります（照明だけ昼間に試したい場合は ATOM Lite で一時的に `window off`）。
   - XIAO `BOOT` 短押し（または `lte> etws ack`）でブザー停止・OLED 解除・ATOM Lite 赤 LED 消灯まで連動します。

---

## 5. （参考）案A：XIAO 単体での時分割 Wi-Fi 運用

> *※現在の既定ビルドは 2 台分離（`2-chip-uart`）モードであり、ESP32-S3 内部 DRAM を `esp_sdr` / `scan_init()` に確保するため `CONFIG_ETWS_STANDALONE_WIFI` は無効化されています。案A は Wi-Fi / lwIP / HTTP コンポーネントを有効化して再構成した場合の参考手順です。*

ATOM Lite を使わず XIAO 1台で完結させたい場合は、**同梱純正 FPC アンテナを装着したまま** XIAO の CLI で以下を設定します（LTE 受信を `esp_sdr_suspend()` で一時停止し、HTTP 通信後に自動復帰します）：

```text
lte> etws wifi MyHomeSSID MyHomePassword
lte> etws api url http://192.168.1.50:8123/api/services/light/turn_on
lte> etws api token eyJhbGciOiJIUzI1NiIsInR5cCI6...
lte> etws api window on 18:00 08:00
lte> etws api enable 1
lte> etws api test
```

*(既存 CLI `etws time set <unix_sec>`, `etws status`, `etws api show` もそのまま利用できます。)*

---

## 6. ホスト自動テスト（Linux / macOS）

```sh
./apps/cell_scan/tests/run_host_tests.sh
```

`sib16_test` / `timing_test` / `bands_test` / `distributed_grid_test` / `etws_decode_test` / `etws_hw_ui_test` / `etws_api_test` / `etws_integration_test` / `etws_uart_test`（サイクル精度 8N1 波形・32bit CCOUNT ラップアラウンド検証）/ `atom_bridge_test`（C++11 `-std=gnu++11`・49.7 日ロールオーバー・深さ認識 JSON・遅延 secondary 昇格・単一パス描画・`ButtonTracker` / `LineReader`・CLI 検証）/ `autoscan_test`（JP LTE 自動スキャン・セル順位付け・固定ロックモード・NVS 永続化）/ `cell_scan_cli_test`（CLI 引数・URL・ヘルプ検証）/ `core2_monitor_test`（Core 2 UTF-8 ラップ・`Core2AlertState` 30 秒安全停止検証）の **CTest 全 13 テスト** が ASan/UBSan 有効で実行され、加えて `atom_lite_bridge.ino` と `core2_etws_monitor.ino` のモック Arduino `-std=gnu++11 -Wall -Wextra -Werror` 構文検査も行われます。
