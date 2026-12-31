<div align="center">

# NoModem-ETWS

**ESP32-S3 SDR 受信専用 LTE 緊急地震速報・津波警報（ETWS / CMAS）受信機**  
**＆ SH1107 OLED / ブザー / M5Stack ATOM Lite Wi-Fi・Home Assistant ブリッジ**

![ESP32-S3](https://img.shields.io/badge/chip-ESP32--S3_(Receive--Only)-blue)
![ESP-IDF](https://img.shields.io/badge/ESP--IDF-6.1.1-blue)
![ATOM Lite](https://img.shields.io/badge/bridge-M5Stack_ATOM_Lite-teal)
![licence](https://img.shields.io/badge/licence-AGPL--3.0-lightgrey)

[日本語](README.ja.md) | [English](README.md)

</div>

商用 4G LTE の報知チャネル（Paging `P-RNTI` / `SIB10` / `SIB11` / `SIB12`）を受信専用の ESP32-S3 SDR で直接監視し、緊急災害速報を OLED 表示・ブザー吹鳴・Wi-Fi 経由の Home Assistant 通知につなぐシステムです。

- **受信専用で連続監視:** SIM カード・モデムチップ不要。LTE 送信コードはビルド時に排除・自動検証（`apps/cell_scan/no_tx.cmake`）します。
- **日本バンド自動スキャン＆即時警報:** 初回起動時に日本向け LTE バンドを自動スキャンして NVS に保存し、SH1107 OLED（128×64）と `M5STACK-U132` ブザー（音量 3/10・安全上限 30 秒）で通知します。
- **2台分離アーキテクチャ:** Wi-Fi / NTP / 夜間時間帯ルール / Home Assistant 連携を `M5Stack ATOM Lite` に分離しているため、受信機（ESP32-S3）が Wi-Fi 切り替えで LTE 監視を止めません。

本リポジトリは [jonathanmuller/NoModem](https://github.com/jonathanmuller/NoModem)（元の README: [README.upstream.md](README.upstream.md)）および TDD / 分散 SI 拡張を含む [KuriGohan-Kamehameha/NoModem](https://github.com/KuriGohan-Kamehameha/NoModem) をベースにしています。`components/` および `third_party/` は **NoModem コア領域として原則凍結** し、ETWS 関連の開発は `apps/` 配下へ分離しています（詳細は [docs/upstream_diff.md](docs/upstream_diff.md)）。

> [!NOTE]
> **対象地域（既定値：日本国内向け構成）：**  
> 3GPP TS 36.331 / TS 23.038 準拠の `Paging` / `SIB10` / `SIB11` / `SIB12` デコーダ本体（`apps/cell_scan/main/etws_decode.c`）は国際標準仕様ですが、**起動時の `AUTOSCAN` バンド表（`autoscan.c`：国内 B41 / B1 / B3 上半）・タイムゾーン既定値（JST `UTC+09:00`, `tz_offset_min = 540`）・OLED 災害漢字→半角カタカナ辞書（`oled_font_jp.h`）は日本の商用 4G LTE 網向けに初期設定** されています（海外の `1840–2780 MHz` 圏で実験する場合は、手動 `scan` ＋ `etws lock mode fixed` / `etws lock freq <MHz>` と `atom_bridge_core.h` の `tz_offset_min` 変更または `window off` で利用可能です）。

---

## ⚠️ 作業前に必読（電波法・技適・破損防止）

### 電波法・技適（同梱純正 FPC アンテナ必須）

`apps/cell_scan` は LTE 送信シンボルを含まない受信専用設計ですが、起動時の `esp_sdr_init()` で 2.4 GHz Wi-Fi PHY のフル RF キャリブレーションが実行されます。そのため **Seeed Studio XIAO ESP32S3 Plus には、技適範囲内の同梱純正 FPC アンテナを必ず装着** してください（無印 C3/S3 向け 2.4 GHz ロッドアンテナは使用しないでください）。

### 通信の秘密への配慮（電波法第59条・PagingRecord 即時破棄設計）

`P-RNTI (0xFFFE)` の `Paging` メッセージには、セル共通の `etws-Indication` / `cmas-Indication-r9` / `systemInfoModification` フラグと、個別加入者端末を呼び出す `PagingRecord`（`S-TMSI` / `IMSI`）が平文で同居しています。本実装では、**`etws_decode_paging()` がセル共通の緊急・報知フラグのみを抽出** し、`PagingRecord` は UPER ビット走査時に変数へ格納せず即座に読み飛ばします（`etws_paging_t` にレコード有無フラグすら保持しません）。さらに `etws_rx_ingest_paging_pdu()` で復号直後にスタック上の生 `Paging` PDU バッファ全体を `etws_secure_zero()` でゼロ消去しており、個別識別子や生 `Paging` データをシリアル・UART・Wi-Fi / Home Assistant・NVS へ出力・記録することは一切ありません。

### ハードウェア破損防止 3 原則

1. **`M5STACK-U132` ブザーを通常 Grove ケーブルで `U006` ハブに直挿ししない**  
   U006 は全ポート完全並列のため、OLED の `SDA`（プルアップで待機時 HIGH）と直結し、ブザーコイルが過熱・破損します。黄線（`SIG`）は必ず XIAO `D3 (GPIO4)` へ単独直結してください。
2. **2台それぞれに USB-C 給電している間は、赤線（`5V`）を絶対に繋がない**  
   逆流防止ダイオードがないため、接続してよいのは **`GND` と 3.3 V 信号線（`D6 -> G26`、`G32 -> D7`）のみ** です（常設時の USB-C 1 本給電化手順は [docs/wiring_and_setup.md](docs/wiring_and_setup.md) の 2.4 節を参照）。
3. **`U006` から出る未使用オスピンは必ずビニールテープ等で絶縁する**  
   ポート2 の黄・白、ポート3 の赤（`5V`）・黄・白の露出端子を保護してください。

---

## システム構成（推奨：2台分離構成）と必要機材

```text
[商用 4G LTE 基地局]
        │  (同梱純正 FPC アンテナで連続受信)
        ▼
[Seeed Studio XIAO ESP32S3 Plus]  (apps/cell_scan)
  ├─ ETWS デコード (Paging P-RNTI / SIB10 / SIB11 / SIB12)
  ├─ SH1107 OLED (U119) 表示       ── U006 経由 I2C (D4/GPIO5, D5/GPIO6)
  ├─ M5STACK-U132 警報ブザー吹鳴   ── D3 (GPIO4) LEDC PWM
  ├─ D6 (GPIO43) 3.3V UART 115200 ── NDJSON 1行送信 (8N1)
  └─ D7 (GPIO44) リモート ACK 入力 ◄── G32 (白) 500 ms LOW (解除) / 120 ms PONG
        │  (GND・D6→G26・G32→D7 のみ接続。USB 2本給電時は 5V 接続厳禁)
        ▼
[M5Stack ATOM Lite]               (apps/atom_lite_bridge)
  ├─ G26(黄) RX で NDJSON 受信 / G32(白) で ACK・PONG 応答
  ├─ 常時 Wi-Fi STA ＋ NTP 時刻同期 (ntp.nict.jp / JST)
  ├─ SIB10 1.5s グレース待機・重複抑止・夜間時間帯ルール判定 (既定: 18:00〜08:00)
  └─ Home Assistant REST API POST  ── 夜間のみ照明 ON 等
```

| 機材 | 区分 | 役割 |
|---|---|---|
| **Seeed Studio XIAO ESP32S3 Plus**（＋同梱純正 FPC アンテナ） | 必須 | LTE 受信・ETWS 解析・OLED 表示・ブザー吹鳴・UART 送信（`apps/cell_scan`） |
| **M5Stack Unit OLED（U119 / SH1107）** | 必須推奨 | 128×64 モノクロ OLED（I2C `0x3C`）。未接続でもヘッドレス動作可 |
| **M5STACK-U132** | 必須 | パッシブブザー（電源は U006、信号 `SIG` は XIAO `D3 / GPIO4`） |
| **M5Stack Unit HUB（U006）** | 必須 | パッシブ 1→3 分岐ハブ（ブレッドボード代替） |
| **M5STACK-A096**（Grove–デュポン変換ケーブル） | 必須 | オス・メス各 5 本セットからメス×3・オス×2 を使用（＋通常 Grove×1） |
| **M5Stack ATOM Lite** | 必須（推奨構成） | 常時 Wi-Fi / NTP / 夜間判定 / Home Assistant 連携（`apps/atom_lite_bridge`） |

---

## Step 1: 配線手順（ブレッドボード不要）

![NoModem-ETWS 2台分離構成（U006＋ATOM Lite・ブレッドボード不要）配線イメージ](docs/img/etws_wiring_u006_atom.ja.png)

> ※上図は **常設運用時（XIAO ESP32S3 Plus の USB-C 1箇所のみで全体給電）** の実体配線図です。通電前には必ず下表と XIAO 裏面シルク印字（`5V`, `GND`, `D3`, `D4`, `D5`, `D6`, `D7`）で実配線を確認してください。なお `D2 (GPIO3)` は JTAG ストラッピングピンのため未使用です。

| 接続区間 | 使うケーブル | 黒 (`GND`) | 赤 (`5V`) | 黄 (`SDA`/`SIG`/`RX`) | 白 (`SCL`/`NC`/`ACK`) |
|---|---|---|---|---|---|
| **XIAO ↔ U006 ポート0** | メス #1 | XIAO `GND` | XIAO `5V` | XIAO `D4 (GPIO5)` | XIAO `D5 (GPIO6)` |
| **U006 ポート1 ↔ OLED (U119)** | 通常 Grove | そのまま直結 | そのまま直結 | そのまま直結 (`SDA`) | そのまま直結 (`SCL`) |
| **U006 ポート2 出力側** | オス #1 | メス#2 の黒へ | メス#2 の赤へ | **× 未接続・絶縁** | **× 未接続・絶縁** |
| **U132（ブザー）側** | メス #2 | オス#1 の黒へ | オス#1 の赤へ | **XIAO `D3 (GPIO4)` へ直結** | **× 未接続・絶縁 (`NC`)** |
| **U006 ポート3 出力側** | オス #2 | メス#3 の黒へ | **メス#3 の赤へ（※）** | **× 未接続・絶縁** | **× 未接続・絶縁** |
| **ATOM Lite Grove 側** | メス #3 | オス#2 の黒へ | **オス#2 の赤へ（※）** | **XIAO `D6 (GPIO43)` へ直結** (`G26` RX) | **XIAO `D7 (GPIO44)` へ直結** (`G32` ACK 出力) |

> **※ 赤線（`5V`）と USB-C 給電に関する重要注意**
> - **常設運用時（上図の状態：XIAO の USB-C 1箇所のみで全体給電）**：ATOM Lite の USB-C は未接続のまま、U006 ポート3（オス#2）と ATOM Lite（メス#3）の赤（`5V`）を接続します。
> - **初期設定・ファーム書き換え時（ATOM Lite にも PC の USB-C を挿す場合）**：逆流防止ダイオードがないため、**必ず先にポート3 ↔ ATOM Lite 間の赤（`5V`）デュポン接続だけを抜いて絶縁** してから両方の USB-C を挿してください（設定完了後に ATOM Lite の USB-C を抜いて赤 `5V` を繋ぎ直します）。

---

## Step 2: ビルドと書き込み

まず本リポジトリをクローンします（既定ブランチは `develop` です）。

```sh
git clone https://github.com/mah-jp/NoModem-ETWS.git
cd NoModem-ETWS
```

### 2.1 XIAO ESP32S3 Plus（`apps/cell_scan` / ESP-IDF v6.1.1）

```sh
# ESP-IDF v6.1.1 環境を有効化（例: . "$HOME/esp/esp-idf/export.sh"）
. "$IDF_PATH/export.sh"
cd apps/cell_scan
idf.py set-target esp32s3
idf.py build
idf.py -p /dev/ttyACM0 flash monitor          # Linux 例
# idf.py -p /dev/cu.usbmodem101 flash monitor  # macOS 例
```

- ビルド時に `no_tx.cmake`（LTE 送信シンボル 0 件検証）および `radio_guard.ld` が自動実行されます。
- 初回起動は 2 秒待機後に日本向けバンド自動スキャン（`AUTOSCAN`）を実行し、最適セルを NVS へ保存して自動ロック＆ETWS 監視を開始します（待機中や監視中にキー入力すると `lte>` シェルが開きます）。
- Kconfig 詳細（固定周波数ロック `FIXED`・ブザー音量・ルール時刻等）は [docs/wiring_and_setup.md](docs/wiring_and_setup.md) の 3.1 節を参照してください。

### 2.2 M5Stack ATOM Lite（`apps/atom_lite_bridge` / `arduino-cli`）

外部ライブラリ不要（Arduino-ESP32 標準ライブラリのみ）でビルドできます。リポジトリルート（`NoModem-ETWS/`）で実行してください。

```sh
# M5Stack 公式ボード定義の場合:
arduino-cli compile --fqbn m5stack:esp32:m5stack_atom apps/atom_lite_bridge
arduino-cli upload  --fqbn m5stack:esp32:m5stack_atom -p /dev/ttyUSB0 apps/atom_lite_bridge          # Linux 例
# arduino-cli upload --fqbn m5stack:esp32:m5stack_atom -p /dev/cu.usbserial-XXXXXXXX apps/atom_lite_bridge  # macOS 例

# Espressif esp32 コアを使う場合の FQBN 例: esp32:esp32:m5stack-atom
```

書き込み後、シリアルモニタ（`115200 bps`）を開き、Wi-Fi・Home Assistant・夜間ルールを NVS に保存します（パスワード・トークンは `status` 表示時に自動マスクされます）。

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

- 既定値：`window on 18:00 08:00`（JST `+09:00`）、`cooldown 30`（30 秒）、`allow_test 1`、`allow_no_time 0`（NTP 未同期時の誤発火防止）。全コマンドは `help`（または `?`）で確認できます。
- **RGB LED（`GPIO27`）状態表示**：
  - 橙点灯：Wi-Fi 接続中 / NTP 待機中
  - 緑点灯：Wi-Fi 接続＆NTP 同期完了（待機中）
  - 水色点滅：XIAO から UART `ping` 受信 OK
  - 赤点滅：ETWS 緊急速報を受信・通知中（解除操作まで継続）
  - 紫点灯（5 秒）：ポリシールール（昼間時間帯・クールダウン等）で HA 送信をスキップ

---

## Step 3: 動作確認と日常操作

### 4 ステップ一気通貫テスト

1. **XIAO 単体（OLED ＋ ブザー）**：`lte>` シェルで以下を実行します（`help` で全コマンド確認可）。
   ```text
   lte> oled test
   lte> buzzer vol 3      # 音量変更 (1..10, 既定 3=マイルド, NVS 保存)
   lte> buzzer test       # 2 kHz の短いテスト音を 2 回鳴らして自動停止
   ```
2. **XIAO → ATOM Lite UART 導通テスト**：
   ```text
   lte> etws uart test
   ```
   ATOM Lite 側モニタに `[UART] PING from XIAO OK!` と表示され、LED が水色に点滅すれば結線成功です。
3. **ATOM Lite → Home Assistant 疎通テスト**：ATOM Lite 側モニタで次を実行し、時間帯ルールをバイパスして照明等が反応することを確認します。
   ```text
   test
   ```
4. **模擬緊急地震速報テスト（通し確認）**：
   - XIAO で `lte> etws sim eq` を実行（または監視中に XIAO `BOOT` ボタンを 2 秒以上長押し）。
   - OLED に `!! EARTHQUAKE !! SIM` / `UART:TX` が表示され、ブザーが鳴り、ATOM Lite 経由で夜間なら HA API 実行（昼間なら `SKIP (OUT_OF_WINDOW)`）となります。
   - XIAO `BOOT` 短押し（または `lte> etws ack`）でブザー停止・OLED 解除・ATOM Lite 赤 LED 消灯まで連動することを確認します。

### 本体ボタン操作早見表

| 端末 | 操作 | 動作 |
|---|---|---|
| **XIAO `BOOT` (`GPIO0`)** | 短押し（1 秒未満） | ブザー停止・OLED 解除・ATOM Lite へ `ack` 送信（赤 LED 消灯） |
| **XIAO `BOOT` (`GPIO0`)** | 長押し（2 秒以上） | 模擬緊急地震速報（`ETWS_SIM_EARTHQUAKE`）を発火 |
| **ATOM Lite 本体ボタン** | 短押し | 赤 LED 消灯・XIAO へ 500 ms リモート `ack` 送信 |

> ※日中に HA 連携だけ試したい場合は ATOM Lite で一時的に `window off` にし、確認後 `window on 18:00 08:00` へ戻してください。各 CLI は `help` / `?` で全コマンドと引数を確認できます。

---

## ホスト自動テスト（Linux / macOS）

実機なしでロジック・状態遷移・UART 8N1 波形・OLED 描画境界・ATOM Lite ブリッジの振る舞いを一括検証できます。

```sh
./apps/cell_scan/tests/run_host_tests.sh
```

- **CMake / CTest 全 12 ターゲット**（ASan + UBSan + `-Wall -Wextra -Werror`）：`sib16_test` / `timing_test` / `bands_test` / `distributed_grid_test` / `etws_decode_test` / `etws_hw_ui_test` / `etws_api_test` / `etws_integration_test` / `etws_uart_test` / `atom_bridge_test` / `autoscan_test` / `cell_scan_cli_test`
- **レガシー C11 スモークビルド** 4 件
- **Arduino `.ino` 構文検査** 1 件（`atom_lite_bridge.ino`、`-std=gnu++11 -Wall -Wextra -Werror`）

---

## 準拠仕様とプロトコル検算リファレンス

`apps/cell_scan/` 内の ETWS / CMAS / Paging UPER デコーダおよび SI ウィンドウ・スケジューラは、外部 OSS からのコード流用を行わず、以下の公開標準仕様書から直接実装しています。

- **標準仕様**:
  - `3GPP TS 36.331` — LTE RRC（`Paging`、`SIB1` `schedulingInfoList` および Section 5.2.3 の SI ウィンドウ計算、`SIB10`、`SIB11`、`SIB12-r9`、`SIB16-v1130`）
  - `3GPP TS 36.304` — Paging Frame / Paging Occasion 計算
  - `3GPP TS 36.211 / 36.212 / 36.213 / 36.321` — 下り物理層、TDD UL/DL 構成および PHICH $m_i$ テーブル、DCI フォーマット 1A / 1C、SI / Paging の冗長バージョン（`RV`）
  - `3GPP TS 23.041 / TS 23.038` — CBS ページ構成、ETWS `warningType`、UCS-2 / GSM 7-bit / UTF-8 文字符号化
  - `ITU-T X.691` — ASN.1 Unaligned Packed Encoding Rules（UPER）
- **仕様照合・テストベクタ検算用の外部リファレンス（コード流用・同梱なし）**:
  - [pycrate](https://github.com/pycrate-org/pycrate)（`pycrate_asn1dir.RRCLTE`、LGPL-2.1-or-later）— 3GPP ASN.1 スキーマからの UPER 16進テストベクタ生成および相互検算（`apps/cell_scan/tests/sib16_test.c` のフィクスチャ生成等に使用、コード非同梱）
  - [Wireshark](https://gitlab.com/wireshark/wireshark)（`lte-rrc` / `cell_broadcast` dissectors）— UPER ビット列および CBS ペイロードのビット単位検算
  - [srsRAN 4G](https://github.com/srsran/srsRAN_4G)（`srsue/src/stack/rrc/rrc_SI.cc` / `lib/src/asn1/rrc_asn1.cc`）— SI ウィンドウ計算（TS 36.331 Section 5.2.3）等の挙動照合（※物理層ヘッダ等の上流同梱分については [third_party/README.md](third_party/README.md) を参照）

---

## ディレクトリ構成と関連ドキュメント

| パス | 区分 | 説明 |
|---|---|---|
| `apps/cell_scan/` | **ETWS 開発領域** | XIAO ESP32S3 Plus 受信専用ファームウェア（ETWS 解析・OLED・ブザー・JP 自動スキャン・UART・ホストテスト） |
| `apps/atom_lite_bridge/` | **ETWS 開発領域** | M5Stack ATOM Lite Wi-Fi / NTP / 夜間ルール / Home Assistant ブリッジ |
| `components/` / `third_party/` | **凍結コア領域** | NoModem コア（原則ノータッチ。差分記録は [docs/upstream_diff.md](docs/upstream_diff.md)） |
| `apps/lte_sockets/` / `apps/mhz20/` / `scripts/` / `private/` | 上流同梱 | 本家 NoModem 由来の実験アプリ・スクリプト群（受信専用構成では未使用） |

- [README.md](README.md) — 英語版 README（English README）
- [docs/wiring_and_setup.md](docs/wiring_and_setup.md) — Kconfig 全項目・常設 USB-C 1 本給電化・ブザー音色・案A（単体時分割 Wi-Fi 参考手順）を含む詳細ガイド
- [docs/upstream_diff.md](docs/upstream_diff.md) — コア凍結方針と本家 `components/` との最小差分記録
- [README.upstream.md](README.upstream.md) — 本家 NoModem の元の README

---

## ライセンスと謝辞

**GNU AGPL-3.0**（[LICENSE](LICENSE)）。`components/esp_sdr` は GPL-3.0-or-later です。各ファイルの SPDX ヘッダおよび [third_party/README.md](third_party/README.md) も参照してください。

- 本家プロジェクト: [jonathanmuller/NoModem](https://github.com/jonathanmuller/NoModem)
- TDD / 分散 SI 拡張: [KuriGohan-Kamehameha/NoModem](https://github.com/KuriGohan-Kamehameha/NoModem)
- 利用 OSS: [srsRAN 4G](https://github.com/srsran/srsRAN_4G) (AGPL-3.0)、[ESPARGOS esp-sdr](https://github.com/ESPARGOS/esp-sdr) (GPL-3.0-or-later)、[esp-sdr-zephyr](https://github.com/cyber-murmel/esp-sdr-zephyr)
