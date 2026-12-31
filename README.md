<div align="center">

# NoModem-ETWS

**ESP32-S3 SDR Receive-Only LTE Emergency Alert (ETWS / CMAS) Receiver for Japan**  
**& SH1107 OLED / Buzzer / M5Stack ATOM Lite Wi-Fi & Home Assistant Bridge**

![ESP32-S3](https://img.shields.io/badge/chip-ESP32--S3_(Receive--Only)-blue)
![ESP-IDF](https://img.shields.io/badge/ESP--IDF-6.1.1-blue)
![ATOM Lite](https://img.shields.io/badge/bridge-M5Stack_ATOM_Lite-teal)
![licence](https://img.shields.io/badge/licence-AGPL--3.0-lightgrey)

[日本語](README.ja.md) | [English](README.md)

</div>

Passively monitors commercial 4G LTE broadcast channels (Paging `P-RNTI 0xFFFE` / `SIB10` / `SIB11` / `SIB12`) on a receive-only ESP32-S3 SDR and delivers emergency disaster alerts to an SH1107 OLED display, a passive buzzer, and Home Assistant over Wi-Fi.

- **Continuous receive-only monitoring:** No SIM card or cellular modem chip required. LTE transmit code is excluded and verified automatically at build time (`apps/cell_scan/no_tx.cmake`).
- **Japanese LTE band autoscan & immediate alerting:** Automatically scans Japanese LTE bands on first boot, saves the strongest cell to NVS, and alerts via an SH1107 OLED (128×64) and `M5STACK-U132` buzzer (default volume 3/10, 30-second safety cutoff).
- **2-chip split architecture:** Offloads Wi-Fi, NTP, overnight time-window rules, and Home Assistant integration to an `M5Stack ATOM Lite`, so the ESP32-S3 receiver never pauses LTE monitoring for Wi-Fi switching.

This repository is based on [jonathanmuller/NoModem](https://github.com/jonathanmuller/NoModem) (original README: [README.upstream.md](README.upstream.md)) and [KuriGohan-Kamehameha/NoModem](https://github.com/KuriGohan-Kamehameha/NoModem) (TDD / distributed SI extensions). `components/` and `third_party/` are **kept frozen as the NoModem core**, while ETWS features are isolated under `apps/` (details in [docs/upstream_diff.md](docs/upstream_diff.md), in Japanese).

> [!IMPORTANT]
> **Target Region — Pre-Configured for Japan by Default:**  
> While the underlying 3GPP TS 36.331 / TS 23.038 `Paging` / `SIB10` / `SIB11` / `SIB12` UPER & CBS decoder (`apps/cell_scan/main/etws_decode.c`) follows international standards, **this firmware is pre-configured out of the box for commercial 4G LTE networks in Japan**:
> - **Boot `AUTOSCAN` band table (`autoscan.c`):** Scans Japanese LTE allocations only — Band 41 (`2545–2645 MHz`), Band 1 (`2110–2170 MHz`), and upper Band 3 (`1840–1880 MHz`), with a `2550.6 MHz` fallback.
> - **Clock & overnight rule defaults (`atom_bridge_core.h` / `Kconfig.projbuild`):** Defaults to **JST (`UTC+09:00`, `tz_offset_min = 540`)** and `ntp.nict.jp` (with `pool.ntp.org` fallback).
> - **OLED character rendering (`oled_font_jp.h`):** Supports ASCII plus half-width Katakana with a Japanese JMA/FDMA disaster Kanji-to-Katakana dictionary (full UTF-8 text is still emitted over UART NDJSON).
>
> *To experiment outside Japan (on any LTE carrier within the ESP32-S3 SDR's `1840–2780 MHz` tuning range), run a manual `scan`, lock to your local carrier via `etws lock mode fixed` + `etws lock freq <MHz>`, and adjust `tz_offset_min` in `apps/atom_lite_bridge/atom_bridge_core.h` (or disable the time window via `window off`).*

---

## ⚠️ Read Before Assembly (Radio Regulations & Hardware Protection)

### Radio Regulations / Japan Technical Conformity (`技適`)

Although `apps/cell_scan` contains zero LTE transmit symbols, `esp_sdr_init()` executes a full 2.4 GHz Wi-Fi PHY RF calibration at boot. In Japan, **always attach the bundled genuine FPC antenna certified with `Seeed Studio XIAO ESP32S3 Plus`** (do not attach external 2.4 GHz rod antennas intended for non-Plus XIAO C3/S3 boards), and always comply with your local radio regulations.

### Communications Secrecy & Privacy by Design (Japan Radio Act Article 59)

LTE `Paging` messages (`P-RNTI = 0xFFFE`) multiplex cell-wide flags (`etws-Indication` / `cmas-Indication-r9` / `systemInfoModification`) together with subscriber-specific `PagingRecord` entries (`S-TMSI` / `IMSI`) in cleartext. In this implementation, **`etws_decode_paging()` extracts only the cell-wide broadcast indicators** and skips `PagingRecord` bits in place without decoding, storing, or exposing even record presence in `etws_paging_t`. Immediately afterward (including on CRC-failed or malformed receptions), `etws_rx_ingest_paging_pdu()` scrubs the transient stack PDU buffer with `etws_secure_zero()`. Subscriber identifiers and raw `Paging` PDUs are never logged, saved, or transmitted over serial, UART, Wi-Fi / Home Assistant, or NVS.

### 3 Hardware Damage Prevention Rules

1. **Never plug the `M5STACK-U132` buzzer directly into the `U006` hub with a standard 4-wire Grove cable.**  
   Because `U006` wires all ports in parallel, doing so shorts the buzzer `SIG` line directly to the OLED `SDA` line (pulled HIGH while idle), overheating and damaging the buzzer coil. Always route Yellow (`SIG`) directly to XIAO `D3 (GPIO4)`.
2. **Never connect the Red (`5V`) wire between XIAO and ATOM Lite while both boards are powered via USB-C.**  
   Neither board has a reverse-current protection diode. Only connect **`GND` and the 3.3 V signal lines (`D6 -> G26`, `G32 -> D7`)** when dual-USB powered (see Section 2.4 of [docs/wiring_and_setup.md](docs/wiring_and_setup.md) [Japanese] for permanent single-USB-C power).
3. **Always insulate all unused exposed male pins coming out of `U006` with electrical tape.**  
   Protect Port 2 Yellow & White, and Port 3 Red (`5V`, when dual-USB powered), Yellow & White.

---

## System Architecture (Recommended 2-Chip Split) & Required Hardware

```text
[Commercial 4G LTE Base Station]
        │  (Continuous reception via bundled genuine FPC antenna)
        ▼
[Seeed Studio XIAO ESP32S3 Plus]  (apps/cell_scan)
  ├─ ETWS Decoding (Paging P-RNTI / SIB10 / SIB11 / SIB12)
  ├─ SH1107 OLED (U119) Display    ── I2C via U006 (D4/GPIO5, D5/GPIO6)
  ├─ M5STACK-U132 Alert Buzzer     ── D3 (GPIO4) LEDC PWM
  ├─ D6 (GPIO43) 3.3V UART 115200  ── NDJSON single-line TX (8N1)
  └─ D7 (GPIO44) Remote ACK Input  ◄── G32 (White) 500 ms LOW (clear) / 120 ms PONG
        │  (GND, D6→G26, G32→D7 only; NEVER connect 5V while dual-USB powered)
        ▼
[M5Stack ATOM Lite]               (apps/atom_lite_bridge)
  ├─ G26 (Yellow) RX for NDJSON / G32 (White) for ACK & PONG response
  ├─ Always-on Wi-Fi STA + NTP sync (ntp.nict.jp / JST)
  ├─ 1.5 s SIB10 grace wait, deduplication & time-window rule (default: 18:00–08:00)
  └─ Home Assistant REST API POST  ── e.g., turn on lights at night only
```

| Part | Requirement | Role |
|---|---|---|
| **Seeed Studio XIAO ESP32S3 Plus** (+ bundled genuine FPC antenna) | Required | LTE reception, ETWS decoding, OLED display, buzzer output, UART TX (`apps/cell_scan`) |
| **M5Stack Unit OLED (U119 / SH1107)** | Strongly recommended | 128×64 monochrome OLED (I2C `0x3C`); headless operation also supported |
| **M5STACK-U132** | Required | Passive buzzer (power from U006, `SIG` line to XIAO `D3 / GPIO4`) |
| **M5Stack Unit HUB (U006)** | Required | Passive 1→3 parallel Grove hub (replaces breadboard) |
| **M5STACK-A096** (Grove-to-DuPont cable set) | Required | Uses 3× female & 2× male from the 5-each kit (+ 1× standard Grove cable) |
| **M5Stack ATOM Lite** | Required (recommended setup) | Always-on Wi-Fi / NTP / overnight rule / Home Assistant bridge (`apps/atom_lite_bridge`) |

---

## Step 1: Breadboard-Free Wiring

![NoModem-ETWS 2-chip wiring diagram (U006 + ATOM Lite, breadboard-free)](docs/img/etws_wiring_u006_atom.png)

> *Note:* The diagram above depicts **permanent single-USB-C operation** (the entire setup is powered solely from the XIAO ESP32S3 Plus USB-C port). Before powering on, verify physical wiring against the table below and the silkscreen labels on the back of the XIAO (`5V`, `GND`, `D3`, `D4`, `D5`, `D6`, `D7`). Note that `D2 (GPIO3)` is intentionally unused because it is a JTAG strapping pin.

| Segment | Cable | Black (`GND`) | Red (`5V`) | Yellow (`SDA`/`SIG`/`RX`) | White (`SCL`/`NC`/`ACK`) |
|---|---|---|---|---|---|
| **XIAO ↔ U006 Port 0** | Female #1 | XIAO `GND` | XIAO `5V` | XIAO `D4 (GPIO5)` | XIAO `D5 (GPIO6)` |
| **U006 Port 1 ↔ OLED (U119)** | Standard Grove | Direct | Direct | Direct (`SDA`) | Direct (`SCL`) |
| **U006 Port 2 Output** | Male #1 | To Female #2 Black | To Female #2 Red | **× Unconnected / insulated** | **× Unconnected / insulated** |
| **U132 (Buzzer) Side** | Female #2 | To Male #1 Black | To Male #1 Red | **Direct to XIAO `D3 (GPIO4)`** | **× Unconnected / insulated (`NC`)** |
| **U006 Port 3 Output** | Male #2 | To Female #3 Black | **To Female #3 Red (*)** | **× Unconnected / insulated** | **× Unconnected / insulated** |
| **ATOM Lite Grove Side** | Female #3 | To Male #2 Black | **To Male #2 Red (*)** | **Direct to XIAO `D6 (GPIO43)`** (`G26` RX) | **Direct to XIAO `D7 (GPIO44)`** (`G32` ACK out) |

> **(*) Important Note on the Red (`5V`) Wire and USB-C Power**
> - **Permanent operation (shown above: single USB-C on XIAO powers everything):** Leave ATOM Lite's USB-C unplugged and connect Red (`5V`) between U006 Port 3 (Male #2) and ATOM Lite (Female #3).
> - **Initial setup / flashing (when plugging PC USB-C into ATOM Lite as well):** Because there is no reverse-current protection diode, **always disconnect and insulate the Red (`5V`) DuPont wire between Port 3 and ATOM Lite first** before plugging in both USB-C cables. Once setup is complete, unplug ATOM Lite's USB-C and reconnect Red (`5V`).

---

## Step 2: Build & Flash

Clone the repository first (the default branch is `develop`):

```sh
git clone https://github.com/mah-jp/NoModem-ETWS.git
cd NoModem-ETWS
```

### 2.1 XIAO ESP32S3 Plus (`apps/cell_scan` / ESP-IDF v6.1.1)

```sh
# Activate ESP-IDF v6.1.1 environment (e.g., . "$HOME/esp/esp-idf/export.sh")
. "$IDF_PATH/export.sh"
cd apps/cell_scan
idf.py set-target esp32s3
idf.py build
idf.py -p /dev/ttyACM0 flash monitor          # Linux example
# idf.py -p /dev/cu.usbmodem101 flash monitor  # macOS example
```

- The build automatically runs `no_tx.cmake` (verifies zero LTE transmit symbols) and applies `radio_guard.ld`.
- On first boot, after a 2-second wait, the firmware runs Japanese LTE band autoscan (`AUTOSCAN`), saves the best cell to NVS, locks automatically, and starts ETWS monitoring (press any key during the wait or while monitoring to enter the `lte>` shell).
- For full Kconfig options (fixed-frequency lock `FIXED`, buzzer volume, rule windows, etc.), see Section 3.1 of [docs/wiring_and_setup.md](docs/wiring_and_setup.md) (in Japanese).

### 2.2 M5Stack ATOM Lite (`apps/atom_lite_bridge` / `arduino-cli`)

Builds with no external libraries (uses only standard Arduino-ESP32 libraries). Run from the repository root (`NoModem-ETWS/`):

```sh
# Official M5Stack board package:
arduino-cli compile --fqbn m5stack:esp32:m5stack_atom apps/atom_lite_bridge
arduino-cli upload  --fqbn m5stack:esp32:m5stack_atom -p /dev/ttyUSB0 apps/atom_lite_bridge          # Linux example
# arduino-cli upload --fqbn m5stack:esp32:m5stack_atom -p /dev/cu.usbserial-XXXXXXXX apps/atom_lite_bridge  # macOS example

# Example FQBN when using Espressif's esp32 core: esp32:esp32:m5stack-atom
```

After flashing, open the serial monitor (`115200 bps`) and save your Wi-Fi, Home Assistant, and time-window settings to NVS (passwords and tokens are automatically masked in `status` output):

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

- Defaults: `window on 18:00 08:00` (JST `+09:00`), `cooldown 30` (30 seconds), `allow_test 1`, `allow_no_time 0` (prevents false triggers before NTP sync). Run `help` (or `?`) to list all commands.
- **RGB LED (`GPIO27`) status indicators:**
  - Amber solid: Connecting to Wi-Fi / waiting for NTP sync
  - Green solid: Wi-Fi connected & NTP synced (idle monitoring)
  - Cyan blink: Received UART `ping` from XIAO
  - Red blink: Active ETWS alert received/notifying (until acknowledged)
  - Purple solid (5 s): HA POST skipped by policy rule (outside window, cooldown, etc.)

---

## Step 3: Verification & Daily Operation

### 4-Step End-to-End Verification

1. **XIAO standalone (OLED + buzzer):** Run the following in the `lte>` shell (`help` shows all commands):
   ```text
   lte> oled test
   lte> buzzer vol 3      # Set volume (1..10, default 3=mild, saved to NVS)
   lte> buzzer test       # Plays two short 2 kHz test beeps and stops automatically
   ```
2. **XIAO → ATOM Lite UART link test:**
   ```text
   lte> etws uart test
   ```
   Wiring is verified when ATOM Lite prints `[UART] PING from XIAO OK!` and blinks cyan.
3. **ATOM Lite → Home Assistant connectivity test:** Run the following on ATOM Lite's serial monitor to bypass the time-window rule and confirm your device responds:
   ```text
   test
   ```
4. **Simulated earthquake warning test (full path):**
   - Run `lte> etws sim eq` on XIAO (or long-press XIAO's `BOOT` button for 2+ seconds while monitoring).
   - The OLED displays `!! EARTHQUAKE !! SIM` / `UART:TX`, the buzzer sounds, and ATOM Lite triggers the HA API if inside the active window (or logs `SKIP (OUT_OF_WINDOW)` during daytime).
   - Short-press XIAO's `BOOT` button (or run `lte> etws ack`) to verify that buzzer mute, OLED clear, and ATOM Lite red LED clear all synchronize.

### Physical Button Quick Reference

| Device | Action | Behavior |
|---|---|---|
| **XIAO `BOOT` (`GPIO0`)** | Short press (< 1 s) | Mute buzzer, clear OLED, send `ack` to ATOM Lite (clears red LED) |
| **XIAO `BOOT` (`GPIO0`)** | Long press (≥ 2 s) | Inject simulated earthquake warning (`ETWS_SIM_EARTHQUAKE`) |
| **ATOM Lite button** | Short press | Clear red LED and send 500 ms remote `ack` pulse to XIAO |

> *Tip:* To test Home Assistant integration during the daytime, temporarily run `window off` on ATOM Lite and restore it afterward with `window on 18:00 08:00`. Both CLIs support `help` / `?` for all commands and arguments.

---

## Host Automated Tests (Linux / macOS)

Verify decoding logic, state transitions, UART 8N1 waveform timing, OLED rendering bounds, and ATOM Lite bridge behavior without hardware:

```sh
./apps/cell_scan/tests/run_host_tests.sh
```

- **12 CMake / CTest targets** (ASan + UBSan + `-Wall -Wextra -Werror`): `sib16_test` / `timing_test` / `bands_test` / `distributed_grid_test` / `etws_decode_test` / `etws_hw_ui_test` / `etws_api_test` / `etws_integration_test` / `etws_uart_test` / `atom_bridge_test` / `autoscan_test` / `cell_scan_cli_test`
- **4 legacy C11 smoke builds**
- **1 Arduino `.ino` syntax check** (`atom_lite_bridge.ino`, `-std=gnu++11 -Wall -Wextra -Werror`)

---

## Specifications & Protocol Verification References

The ETWS / CMAS / Paging UPER decoders and SI window scheduler under `apps/cell_scan/` are implemented directly from public standard specifications with **no source code copied from external OSS**.

- **Standard Specifications:**
  - `3GPP TS 36.331` — LTE RRC (`Paging`, `SIB1` `schedulingInfoList` and Section 5.2.3 SI window calculation, `SIB10`, `SIB11`, `SIB12-r9`, `SIB16-v1130`)
  - `3GPP TS 36.304` — Paging Frame / Paging Occasion calculation
  - `3GPP TS 36.211 / 36.212 / 36.213 / 36.321` — Downlink PHY, TDD UL/DL configuration & PHICH $m_i$ tables, DCI formats 1A / 1C, and SI / Paging Redundancy Version (`RV`)
  - `3GPP TS 23.041 / TS 23.038` — CBS page structure, ETWS `warningType`, and UCS-2 / GSM 7-bit / UTF-8 data coding schemes
  - `ITU-T X.691` — ASN.1 Unaligned Packed Encoding Rules (UPER)
- **External Tools for Specification Cross-Checking & Test-Vector Verification (no code bundled):**
  - [pycrate](https://github.com/pycrate-org/pycrate) (`pycrate_asn1dir.RRCLTE`, LGPL-2.1-or-later) — Generates and cross-checks UPER hex test vectors from 3GPP ASN.1 schemas (used for fixtures such as `apps/cell_scan/tests/sib16_test.c`; no code bundled)
  - [Wireshark](https://gitlab.com/wireshark/wireshark) (`lte-rrc` / `cell_broadcast` dissectors) — Bit-level inspection of UPER frames and CBS payloads
  - [srsRAN 4G](https://github.com/srsran/srsRAN_4G) (`srsue/src/stack/rrc/rrc_SI.cc` / `lib/src/asn1/rrc_asn1.cc`) — Behavioral reference for SI window calculation (TS 36.331 Section 5.2.3), etc. (see [third_party/README.md](third_party/README.md) for upstream-bundled PHY headers)

---

## Directory Structure & Related Docs

| Path | Category | Description |
|---|---|---|
| `apps/cell_scan/` | **ETWS app layer** | XIAO ESP32S3 Plus receive-only firmware (ETWS decoding, OLED, buzzer, JP autoscan, UART, host tests) |
| `apps/atom_lite_bridge/` | **ETWS app layer** | M5Stack ATOM Lite Wi-Fi / NTP / overnight rule / Home Assistant bridge |
| `components/` / `third_party/` | **Frozen core** | NoModem core (kept untouched in principle; minimal diff record in [docs/upstream_diff.md](docs/upstream_diff.md)) |
| `apps/lte_sockets/` / `apps/mhz20/` / `scripts/` / `private/` | From upstream | Upstream NoModem experimental apps and scripts (unused in receive-only builds) |

- [README.ja.md](README.ja.md) — Japanese README（日本語 README）
- [docs/wiring_and_setup.md](docs/wiring_and_setup.md) — Detailed setup guide in Japanese covering all Kconfig options, permanent single-USB-C power, buzzer tones, and Option A (standalone time-multiplexed Wi-Fi)
- [docs/upstream_diff.md](docs/upstream_diff.md) — Core freeze policy and minimal `components/` diff record against upstream (in Japanese)
- [README.upstream.md](README.upstream.md) — Original README from upstream NoModem

---

## License & Acknowledgements

**GNU AGPL-3.0** ([LICENSE](LICENSE)). `components/esp_sdr` remains GPL-3.0-or-later. See individual file SPDX headers and [third_party/README.md](third_party/README.md) for details.

- Upstream project: [jonathanmuller/NoModem](https://github.com/jonathanmuller/NoModem)
- TDD / distributed SI extensions: [KuriGohan-Kamehameha/NoModem](https://github.com/KuriGohan-Kamehameha/NoModem)
- Used OSS: [srsRAN 4G](https://github.com/srsran/srsRAN_4G) (AGPL-3.0), [ESPARGOS esp-sdr](https://github.com/ESPARGOS/esp-sdr) (GPL-3.0-or-later), [esp-sdr-zephyr](https://github.com/cyber-murmel/esp-sdr-zephyr)
