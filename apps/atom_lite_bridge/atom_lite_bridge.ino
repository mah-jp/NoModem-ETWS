/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* M5Stack ATOM Lite Wi-Fi / Home Assistant bridge for NoModem ETWS receiver (2-chip split).
 *
 * Role:
 *   - Receives 3.3 V 115200-8N1 NDJSON alert lines from XIAO ESP32S3 Plus (D6 / GPIO43)
 *     on Grove Yellow (G26 via Serial2).
 *   - Sends a 500 ms active-low remote ACK pulse on Grove White (G32) to XIAO D7 (GPIO44)
 *     when the ATOM Lite button is short-pressed or CLI 'ack' is run (plus 120 ms PONG on ping/hb).
 *   - Keeps Wi-Fi STA always connected and syncs wall-clock time via NTP (JST UTC+9).
 *   - Applies SIB10 grace window (1500 ms), dedup, cooldown, and overnight time-window rules.
 *   - Calls Home Assistant REST API (HTTP/HTTPS POST with Bearer token) on matching alerts,
 *     plus optional secondary webhook (url2) for wireless M5Stack Core 2 alert display.
 *
 * Zero external library dependencies: uses only standard Arduino-ESP32 built-ins.
 * Build example (macOS):
 *   arduino-cli compile --fqbn m5stack:esp32:m5stack_atom apps/atom_lite_bridge
 *   arduino-cli upload  --fqbn m5stack:esp32:m5stack_atom -p /dev/cu.usbserial-... apps/atom_lite_bridge
 */
#include <Arduino.h>
#include <HTTPClient.h>
#include <Preferences.h>
#include <WiFi.h>
#include <WiFiClient.h>
#include <WiFiClientSecure.h>
#include <time.h>

#include "atom_bridge_core.h"

using namespace atom_bridge;

static constexpr int      kLedPin       = 27;     // SK6812 RGB LED on ATOM Lite
static constexpr int      kBtnPin       = 39;     // Onboard button (input-only, external pull-up)
static constexpr int      kGrovePinY    = 26;     // Grove Yellow (Serial2 RX from XIAO D6)
static constexpr int      kGrovePinW    = 32;     // Grove White  (active-low ACK TX to XIAO D7)
static constexpr uint32_t kUartBaud     = 115200;
static constexpr size_t   kLineCap      = 1024;
static constexpr size_t   kCliLineCap   = 512;
static constexpr uint32_t kWifiRetryMs  = 15000;
static constexpr uint32_t kHttpTimeout  = 5000;

static Preferences    g_prefs;
static BridgeConfig   g_cfg;
static std::string    g_wifi_ssid;
static std::string    g_wifi_pass;
static AlertCoalescer g_coalescer;

static MonotonicClock64 g_clock;
static LedStateTracker  g_led;
static LastSentInfo     g_last_sent;

static LineReader      g_rx_reader_y(kLineCap);
static LineReader      g_cli_reader(kCliLineCap);
static AckPulseTracker g_ack_pulse;
static bool            g_ack_pin_low = false;

static int64_t  g_last_wifi_try_ms = -1;
static bool     g_ntp_started      = false;
static uint32_t g_rx_count         = 0;
static uint32_t g_hb_count         = 0;
static int64_t  g_last_hb_ms       = -1;
static uint32_t g_ha_ok_count      = 0;
static uint32_t g_ha_err_count     = 0;
static uint32_t g_ha_skip_count    = 0;
static int      g_last_http_code   = 0;
static std::string g_last_rule     = "IDLE";

static ButtonTracker   g_btn;
static int64_t         g_last_led_ms = -1000;

static int64_t monoNowMs() {
    return g_clock.advance(millis());
}

static void setRgb(uint8_t r, uint8_t g, uint8_t b) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
    rgbLedWrite(kLedPin, r, g, b);
#else
    neopixelWrite(kLedPin, r, g, b);
#endif
}

static bool isTimeSynced() {
    return static_cast<int64_t>(time(nullptr)) >= 1700000000LL;
}

static void loadConfig() {
    g_prefs.begin("etws_bridge", true);
    g_wifi_ssid            = g_prefs.getString("ssid", "").c_str();
    g_wifi_pass            = g_prefs.getString("pass", "").c_str();
    g_cfg.ha_enabled       = g_prefs.getBool("ha_en", false);
    g_cfg.ha_url           = g_prefs.getString("ha_url", g_cfg.ha_url.c_str()).c_str();
    g_cfg.ha_bearer        = g_prefs.getString("ha_tok", "").c_str();
    g_cfg.ha_tpl           = g_prefs.getString("ha_tpl", g_cfg.ha_tpl.c_str()).c_str();
    g_cfg.url2             = g_prefs.getString("url2", "").c_str();
    g_cfg.window_enabled   = g_prefs.getBool("win_en", true);
    g_cfg.start_min        = g_prefs.getUShort("win_st", g_cfg.start_min);
    g_cfg.end_min          = g_prefs.getUShort("win_ed", g_cfg.end_min);
    g_cfg.tz_offset_min    = g_prefs.getInt("tz_min", 540);
    g_cfg.allow_test       = g_prefs.getBool("allow_tst", true);
    g_cfg.allow_when_no_time = g_prefs.getBool("allow_nt", false);
    g_cfg.cooldown_sec     = g_prefs.getUInt("cd_sec", 30);
    g_prefs.end();
    sanitizeConfig(g_cfg);
}

static void saveConfig() {
    g_prefs.begin("etws_bridge", false);
    g_prefs.putString("ssid", g_wifi_ssid.c_str());
    g_prefs.putString("pass", g_wifi_pass.c_str());
    g_prefs.putBool("ha_en", g_cfg.ha_enabled);
    g_prefs.putString("ha_url", g_cfg.ha_url.c_str());
    g_prefs.putString("ha_tok", g_cfg.ha_bearer.c_str());
    g_prefs.putString("ha_tpl", g_cfg.ha_tpl.c_str());
    g_prefs.putString("url2", g_cfg.url2.c_str());
    g_prefs.putBool("win_en", g_cfg.window_enabled);
    g_prefs.putUShort("win_st", g_cfg.start_min);
    g_prefs.putUShort("win_ed", g_cfg.end_min);
    g_prefs.putInt("tz_min", g_cfg.tz_offset_min);
    g_prefs.putBool("allow_tst", g_cfg.allow_test);
    g_prefs.putBool("allow_nt", g_cfg.allow_when_no_time);
    g_prefs.putUInt("cd_sec", g_cfg.cooldown_sec);
    g_prefs.end();
}

static void ensureWifiAndNtp() {
    if (g_wifi_ssid.empty()) return;
    int64_t now = monoNowMs();
    if (WiFi.status() != WL_CONNECTED) {
        if (g_last_wifi_try_ms < 0 || (now - g_last_wifi_try_ms) >= static_cast<int64_t>(kWifiRetryMs)) {
            g_last_wifi_try_ms = now;
            Serial.printf("[WIFI] connecting to %s ...\n", g_wifi_ssid.c_str());
            WiFi.mode(WIFI_STA);
            WiFi.begin(g_wifi_ssid.c_str(), g_wifi_pass.c_str());
        }
        return;
    }
    if (!g_ntp_started) {
        configTime(0, 0, "ntp.nict.jp", "pool.ntp.org");
        g_ntp_started = true;
        Serial.printf("[WIFI] connected IP=%s, NTP started\n", WiFi.localIP().toString().c_str());
    }
}

static int httpPostJson(const std::string &url, const std::string &bearer, const std::string &body) {
    if (WiFi.status() != WL_CONNECTED) {
        Serial.println("[HTTP] skip: Wi-Fi disconnected (-101)");
        return -101;
    }
    HTTPClient http;
    http.setTimeout(kHttpTimeout);
    bool began = false;
    bool is_https = (url.rfind("https://", 0) == 0);
    WiFiClient plain_client;
    WiFiClientSecure sec_client;
    if (is_https) {
        Serial.println("[HTTP] WARN: HTTPS without pinned CA (setInsecure)");
        sec_client.setInsecure();
        began = http.begin(sec_client, url.c_str());
    } else {
        began = http.begin(plain_client, url.c_str());
    }
    if (!began) {
        Serial.printf("[HTTP] begin failed: %s (-102: %s)\n", url.c_str(), httpErrorReason(-102));
        return -102;
    }
    http.addHeader("Content-Type", "application/json");
    if (!bearer.empty()) {
        std::string auth = "Bearer " + bearer;
        http.addHeader("Authorization", auth.c_str());
    }
    int code = http.POST(reinterpret_cast<uint8_t *>(const_cast<char *>(body.data())), body.size());
    http.end();
    return code;
}

static void dispatchAlert(const AlertEvent &ev, bool bypass_rules) {
    int64_t now_mono = monoNowMs();
    int64_t unix_sec = static_cast<int64_t>(time(nullptr));

    // Optional Core 2 / secondary wireless webhook (always notified, even in daytime).
    bool url2_ok = false;
    int rc2 = 0;
    if (!g_cfg.url2.empty()) {
        std::string full_json = buildFullAlertJson(ev, unix_sec, g_cfg.tz_offset_min);
        rc2 = httpPostJson(g_cfg.url2, "", full_json);
        url2_ok = (rc2 >= 200 && rc2 < 300);
        Serial.printf("[URL2] POST %s -> %d (%s)\n", g_cfg.url2.c_str(), rc2, httpErrorReason(rc2));
    }

    const char *reason = bypass_rules
        ? "BYPASS"
        : evaluateRules(g_cfg, ev, unix_sec, now_mono, g_last_sent);
    g_last_rule = reason;

    if (!bypass_rules && std::strcmp(reason, "ALLOW") != 0) {
        if (isPolicySkipReason(reason)) {
            g_ha_skip_count++;
        }
        g_led.onRuleSkipped(reason, now_mono, url2_ok);
        if (std::strcmp(reason, "ALREADY_SENT_PRIMARY") == 0) {
            Serial.printf("[HA] SKIP (ALREADY_SENT_PRIMARY: payload has no {{text}}, primary already sent) cat=%s id=%s\n",
                          ev.category.c_str(), ev.msg_id.c_str());
        } else if (isPolicySkipReason(reason)) {
            Serial.printf("[HA] SKIP (%s) cat=%s id=%s\n", reason, ev.category.c_str(), ev.msg_id.c_str());
        } else if (!g_cfg.ha_enabled && !g_cfg.url2.empty() && !url2_ok) {
            g_ha_err_count++;
            g_last_http_code = rc2;
            Serial.printf("[ALERT] ERR: HA disabled and url2 delivery failed (%d: %s) cat=%s id=%s\n",
                          rc2, httpErrorReason(rc2), ev.category.c_str(), ev.msg_id.c_str());
        } else {
            Serial.printf("[HA] INACTIVE (%s%s) cat=%s id=%s\n",
                          reason, url2_ok ? ", url2 notified" : "",
                          ev.category.c_str(), ev.msg_id.c_str());
        }
        return;
    }

    g_led.onDispatchedAlert();
    std::string payload = renderPayload(g_cfg.ha_tpl, ev, unix_sec, g_cfg.tz_offset_min);
    Serial.printf("[HA] POST %s body=%s\n", g_cfg.ha_url.c_str(), payload.c_str());
    int code = httpPostJson(g_cfg.ha_url, g_cfg.ha_bearer, payload);
    g_last_http_code = code;
    if (code >= 200 && code < 300) {
        g_ha_ok_count++;
        g_last_sent.valid    = true;
        g_last_sent.mono_ms  = now_mono;
        g_last_sent.msg_id   = ev.msg_id;
        g_last_sent.serial   = ev.serial;
        g_last_sent.had_text = !ev.text.empty();
        Serial.printf("[HA] OK HTTP %d\n", code);
    } else {
        g_ha_err_count++;
        Serial.printf("[HA] ERR %d (%s)\n", code, httpErrorReason(code));
    }
}

static void triggerRemotePong(int64_t now_ms) {
    g_ack_pulse.triggerDuration(now_ms, AckPulseTracker::kPongPulseMs);
    if (!g_ack_pin_low) {
        digitalWrite(kGrovePinW, LOW);
        g_ack_pin_low = true;
    }
}

static void handleUartLine(const char *src_tag, const std::string &line) {
    int64_t now_mono = monoNowMs();
    AlertEvent ev;
    if (!parseUartLine(line, now_mono, ev)) {
        return;
    }

    if (!ev.is_etws) {
        if (ev.event == "hb") {
            g_hb_count++;
            g_last_hb_ms = now_mono;
            triggerRemotePong(now_mono);
            return;
        }
        g_rx_count++;
        Serial.printf("[UART:%s] %s\n", src_tag, line.c_str());
        if (ev.event == "ping") {
            g_led.onPing(now_mono);
            triggerRemotePong(now_mono);
            Serial.println("[UART] PING from XIAO OK!");
        } else if (ev.event == "ack") {
            g_led.onAck();
            g_coalescer.clearPending();
            if (!g_cfg.url2.empty()) {
                int rc2 = httpPostJson(g_cfg.url2, "", "{\"etws\":false,\"event\":\"ack\"}");
                if (rc2 < 200 || rc2 >= 300) {
                    Serial.printf("[URL2] ACK forward failed: %d (%s)\n", rc2, httpErrorReason(rc2));
                }
            }
            Serial.println("[UART] ACK received -> alert LED cleared");
        }
        return;
    }
    g_rx_count++;
    Serial.printf("[UART:%s] %s\n", src_tag, line.c_str());
    g_coalescer.feedPrimaryOrSecondary(ev, now_mono);
}

static void pollUartStream(HardwareSerial &ser, LineReader &reader, const char *tag) {
    while (ser.available() > 0) {
        int ch = ser.read();
        if (ch < 0) break;
        std::string line;
        LineReader::Status st = reader.feed(static_cast<char>(ch), line);
        if (st == LineReader::LINE_READY) {
            handleUartLine(tag, line);
        } else if (st == LineReader::OVERFLOW) {
            Serial.printf("[UART:%s] ERR: line exceeded %u bytes (dropped until newline)\n",
                          tag, static_cast<unsigned>(reader.capacity()));
        }
    }
}

static void printStatus() {
    int64_t unix_sec = static_cast<int64_t>(time(nullptr));
    std::string iso = formatIsoTime(unix_sec, g_cfg.tz_offset_min);
    Serial.printf("wifi: ssid=%s pass=%s status=%s ip=%s\n",
                  g_wifi_ssid.empty() ? "(empty)" : g_wifi_ssid.c_str(),
                  redactSecret(g_wifi_pass).c_str(),
                  WiFi.status() == WL_CONNECTED ? "CONNECTED" : "DISCONNECTED",
                  WiFi.status() == WL_CONNECTED ? WiFi.localIP().toString().c_str() : "-");
    Serial.printf("time: synced=%d local=%s\n", isTimeSynced() ? 1 : 0, iso.c_str());
    Serial.printf("ha: en=%d url=%s token=%s\n",
                  g_cfg.ha_enabled ? 1 : 0, g_cfg.ha_url.c_str(), redactSecret(g_cfg.ha_bearer).c_str());
    Serial.printf("ha_tpl=%s\n", g_cfg.ha_tpl.c_str());
    Serial.printf("url2=%s\n", g_cfg.url2.empty() ? "(off)" : g_cfg.url2.c_str());
    Serial.printf("rule: window=%s %02u:%02u..%02u:%02u tz_min=%d allow_test=%d allow_no_time=%d cooldown=%lus\n",
                  g_cfg.window_enabled ? "on" : "off",
                  g_cfg.start_min / 60, g_cfg.start_min % 60,
                  g_cfg.end_min / 60, g_cfg.end_min % 60,
                  g_cfg.tz_offset_min, g_cfg.allow_test ? 1 : 0,
                  g_cfg.allow_when_no_time ? 1 : 0,
                  static_cast<unsigned long>(g_cfg.cooldown_sec));
    Serial.printf("stats: uart_rx=%lu hb=%lu last_hb_ms=%lld ha_ok=%lu ha_err=%lu ha_skip=%lu last_http=%d(%s) last_rule=%s\n",
                  static_cast<unsigned long>(g_rx_count),
                  static_cast<unsigned long>(g_hb_count),
                  static_cast<long long>(g_last_hb_ms),
                  static_cast<unsigned long>(g_ha_ok_count),
                  static_cast<unsigned long>(g_ha_err_count),
                  static_cast<unsigned long>(g_ha_skip_count),
                  g_last_http_code,
                  g_last_http_code == 0 ? "-" : httpErrorReason(g_last_http_code),
                  g_last_rule.c_str());
}

static void printHelp() {
    Serial.println("Commands:");
    Serial.println("  help | ?");
    Serial.println("  status");
    Serial.println("  wifi <ssid> [<pass>]");
    Serial.println("  ha url <http://...|https://...>");
    Serial.println("  ha token <bearer>");
    Serial.println("  ha tpl <json object>");
    Serial.println("  ha enable <0|1>");
    Serial.println("  url2 <http://...|https://...|off>");
    Serial.println("  window <on|off> [<HH:MM> <HH:MM>]");
    Serial.println("  allow_test <0|1>");
    Serial.println("  allow_no_time <0|1>");
    Serial.println("  cooldown <0..86400>");
    Serial.println("  test   (immediate HA POST bypassing rules)");
    Serial.println("  sim    (simulated earthquake alert via rules)");
    Serial.println("  ack    (clear alert LED)");
}

static void triggerRemoteAck(int64_t now_ms) {
    g_ack_pulse.trigger(now_ms);
    if (!g_ack_pin_low) {
        digitalWrite(kGrovePinW, LOW);
        g_ack_pin_low = true;
    }
    Serial.println("[ACK] G32 LOW pulse -> XIAO D7 (mute buzzer & clear OLED)");
}

static void updateRemoteAckPin() {
    bool want_low = g_ack_pulse.isLow(monoNowMs());
    if (want_low != g_ack_pin_low) {
        digitalWrite(kGrovePinW, want_low ? LOW : HIGH);
        g_ack_pin_low = want_low;
    }
}

static void performLocalAck(int64_t now_ms) {
    g_led.onAck();
    g_coalescer.clearPending();
    triggerRemoteAck(now_ms);
    if (!g_cfg.url2.empty()) {
        int rc2 = httpPostJson(g_cfg.url2, "", "{\"etws\":false,\"event\":\"ack\"}");
        if (rc2 < 200 || rc2 >= 300) {
            Serial.printf("[URL2] ACK forward failed: %d (%s)\n", rc2, httpErrorReason(rc2));
        } else {
            Serial.printf("[URL2] ACK forwarded -> %d\n", rc2);
        }
    }
}

static void handleCliLine(const std::string &raw) {
    CliResult r = processCliCommand(raw, g_cfg, g_wifi_ssid, g_wifi_pass);
    if (r.save_needed) saveConfig();
    if (!r.message.empty()) Serial.println(r.message.c_str());
    if (r.print_help)   { printHelp(); return; }
    if (r.print_status) { printStatus(); return; }
    if (r.trigger_ack)  { performLocalAck(monoNowMs()); return; }
    if (r.wifi_reconnect) {
        g_ntp_started = false;
        g_last_wifi_try_ms = -1;
        WiFi.disconnect(true);
        ensureWifiAndNtp();
        return;
    }
    if (r.trigger_test) {
        AlertEvent ev;
        ev.is_etws = true; ev.event = "secondary"; ev.category = "TEST";
        ev.msg_id = "0x1103"; ev.serial = "0x0001"; ev.is_test = true; ev.simulated = true;
        ev.text = "ATOM Lite API TEST";
        dispatchAlert(ev, true);
        return;
    }
    if (r.trigger_sim) {
        AlertEvent ev;
        ev.is_etws = true; ev.event = "secondary"; ev.category = "EARTHQUAKE";
        ev.msg_id = "0x1100"; ev.serial = "0x4001"; ev.is_test = false; ev.simulated = true;
        ev.text = "【模擬】緊急地震速報 強い揺れに警戒";
        dispatchAlert(ev, false);
        return;
    }
}

static void pollUsbCli() {
    while (Serial.available() > 0) {
        int ch = Serial.read();
        if (ch < 0) break;
        std::string line;
        LineReader::Status st = g_cli_reader.feed(static_cast<char>(ch), line);
        if (st == LineReader::LINE_READY) {
            handleCliLine(line);
        } else if (st == LineReader::OVERFLOW) {
            Serial.printf("[CLI] ERR: command exceeded %u bytes (dropped until newline)\n",
                          static_cast<unsigned>(g_cli_reader.capacity()));
        }
    }
}

static void pollButton() {
    bool low = (digitalRead(kBtnPin) == LOW);
    int64_t now = monoNowMs();
    ButtonTracker::Event ev_btn = g_btn.poll(low, now);
    if (ev_btn == ButtonTracker::Event::Long) {
        AlertEvent ev;
        ev.is_etws = true; ev.event = "secondary"; ev.category = "EARTHQUAKE";
        ev.msg_id = "0x1100"; ev.serial = "0x4001"; ev.is_test = false; ev.simulated = true;
        ev.text = "【ボタン模擬】緊急地震速報";
        Serial.println("[BTN] long press -> simulated alert");
        dispatchAlert(ev, false);
    } else if (ev_btn == ButtonTracker::Event::Short) {
        performLocalAck(now);
        Serial.println("[BTN] short press -> alert cleared (LED, G32, url2)");
    }
}

static void updateLed() {
    int64_t now = monoNowMs();
    if ((now - g_last_led_ms) < 80) return;
    g_last_led_ms = now;

    LedMode mode = g_led.evaluate(now, WiFi.status() == WL_CONNECTED, isTimeSynced());
    switch (mode) {
        case LedMode::CyanPing: {
            bool on = ((now / 150) % 2) == 0;
            setRgb(0, on ? 40 : 0, on ? 48 : 0);
            break;
        }
        case LedMode::PurpleSkipped:
            setRgb(20, 0, 24);
            break;
        case LedMode::RedAlert: {
            bool on = ((now / 250) % 2) == 0;
            setRgb(on ? 80 : 8, 0, 0);
            break;
        }
        case LedMode::GreenReady:
            setRgb(0, 14, 0);
            break;
        case LedMode::AmberConnecting:
        default:
            setRgb(18, 10, 0);
            break;
    }
}

void setup() {
    Serial.begin(115200);
    delay(200);
    Serial.println("\n=== ATOM Lite ETWS Wi-Fi / Home Assistant Bridge ===");

    pinMode(kBtnPin, INPUT); // GPIO39 is input-only (PCB has external pull-up)
    pinMode(kGrovePinY, INPUT_PULLUP);
    digitalWrite(kGrovePinW, HIGH); // idle HIGH before enabling output to avoid startup glitch
    pinMode(kGrovePinW, OUTPUT);
    digitalWrite(kGrovePinW, HIGH);
    g_ack_pin_low = false;

    Serial2.setRxBufferSize(1024);
    Serial2.begin(kUartBaud, SERIAL_8N1, kGrovePinY, -1); // Grove Yellow (G26)

    loadConfig();
    printStatus();
    Serial.println("Type 'help' for commands.");
    ensureWifiAndNtp();
}

void loop() {
    pollUartStream(Serial2, g_rx_reader_y, "G26");
    pollUsbCli();
    pollButton();
    updateRemoteAckPin();

    AlertEvent ready_ev;
    if (g_coalescer.pollReady(monoNowMs(), ready_ev)) {
        dispatchAlert(ready_ev, false);
    }

    ensureWifiAndNtp();
    updateLed();
    delay(5);
}
