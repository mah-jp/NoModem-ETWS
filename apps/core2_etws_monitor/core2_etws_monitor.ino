/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Optional M5Stack Core 2 ETWS visual & I2S audio alert monitor.
 *
 * Receives alerts EITHER:
 *   (A) Wirelessly via HTTP POST /etws from ATOM Lite's `url2` setting (recommended, no extra wires!), OR
 *   (B) Wired via 3.3 V 115200-8N1 UART JSON on Grove Port A (GPIO33/GPIO32) or Port C (GPIO13).
 *
 * Dependencies: M5Unified (plus built-in WiFi & WebServer).
 * Fill in WIFI_SSID / WIFI_PASS below before flashing (or leave blank for UART-only mode). */
#include <M5Unified.h>
#include <WiFi.h>
#include <WebServer.h>
#include <string>
#include <vector>

#include "../atom_lite_bridge/atom_bridge_core.h"
#include "core2_monitor_core.h"

static const char *WIFI_SSID = "";
static const char *WIFI_PASS = "";

// Use 33 for standard Core 2 Port A (red), or 13 if using M5GO Bottom2 Port C (blue).
static const int      kUartRxPinA  = 33; // Core 2 Port A Yellow
static const uint32_t kUartBaud    = 115200;
static const size_t   kUartLineCap = 1024;
static const int64_t  kWifiRetryMs = 15000;

static WebServer                       g_server(80);
static atom_bridge::LineReader         g_uart_reader(kUartLineCap);
static atom_bridge::MonotonicClock64   g_clock;
static core2_monitor::Core2AlertState  g_alert;
static bool    g_server_started     = false;
static bool    g_wifi_was_connected = false;
static int64_t g_last_wifi_try_ms   = -1;

static void drawAlertBodyLines(const std::string &raw_text, bool clear_old_lines) {
    std::string text = raw_text.empty() ? "(緊急速報を受信)" : raw_text;
    std::vector<std::string> lines = core2_monitor::wrapAlertLines(
        text, core2_monitor::kBodyMaxWidthPx, core2_monitor::kBodyMaxLines);

    M5.Display.setFont(&fonts::efontJA_16);
    M5.Display.setTextColor(TFT_WHITE, TFT_RED);
    for (size_t i = 0; i < core2_monitor::kBodyMaxLines; i++) {
        int y = 84 + static_cast<int>(i) * 18;
        if (clear_old_lines) {
            M5.Display.setCursor(core2_monitor::kMarginX, y);
            M5.Display.println("                                    ");
        }
        if (i < lines.size()) {
            M5.Display.setCursor(core2_monitor::kMarginX, y);
            M5.Display.println(lines[i].c_str());
        }
    }
}

static void showStandby() {
    M5.Speaker.stop();
    M5.Display.fillScreen(TFT_BLACK);
    M5.Display.setTextColor(TFT_GREEN, TFT_BLACK);
    M5.Display.setFont(&fonts::efontJA_16);
    M5.Display.setCursor(core2_monitor::kMarginX, 20);
    M5.Display.println("ETWS MONITOR (STANDBY)");
    M5.Display.setTextColor(TFT_WHITE, TFT_BLACK);
    M5.Display.setCursor(core2_monitor::kMarginX, 56);
    if (WiFi.status() == WL_CONNECTED) {
        M5.Display.printf("Wi-Fi: %s\n", WiFi.localIP().toString().c_str());
        M5.Display.setCursor(core2_monitor::kMarginX, 82);
        M5.Display.printf("url2: http://%s/etws\n", WiFi.localIP().toString().c_str());
    } else if (WIFI_SSID[0] != '\0') {
        M5.Display.println("Wi-Fi: reconnecting... (UART ready)");
    } else {
        M5.Display.println("Wi-Fi: offline (UART ready)");
    }
    M5.Display.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
    M5.Display.setCursor(core2_monitor::kMarginX, 130);
    M5.Display.println("Touch / Btn to mute alert");
}

static void drawFullAlertScreen(const atom_bridge::AlertEvent &ev) {
    std::string header = core2_monitor::buildHeaderBadge(ev);
    std::string id = ev.msg_id.empty() ? "-" : ev.msg_id;
    if (id.size() > 24) {
        id = id.substr(0, 22) + "..";
    }

    M5.Display.fillScreen(TFT_RED);
    M5.Display.setTextColor(TFT_WHITE, TFT_RED);
    M5.Display.setFont(&fonts::efontJA_24);
    M5.Display.setCursor(core2_monitor::kMarginX, 16);
    M5.Display.println(header.c_str());

    M5.Display.setFont(&fonts::efontJA_16);
    M5.Display.setCursor(core2_monitor::kMarginX, 54);
    M5.Display.printf("ID: %s", id.c_str());

    drawAlertBodyLines(ev.text, false);

    M5.Display.setCursor(core2_monitor::kMarginX, 204);
    M5.Display.println("[Touch screen to MUTE]");
}

static bool processIncomingJson(const std::string &json) {
    atom_bridge::AlertEvent ev;
    int64_t now_ms = g_clock.advance(millis());
    if (!atom_bridge::parseUartLine(json, now_ms, ev)) {
        return false;
    }
    core2_monitor::Core2AlertState::EventAction act = g_alert.onEvent(ev, now_ms);
    switch (act) {
        case core2_monitor::Core2AlertState::EventAction::AckStandby:
            showStandby();
            break;
        case core2_monitor::Core2AlertState::EventAction::NewAlert:
            drawFullAlertScreen(ev);
            break;
        case core2_monitor::Core2AlertState::EventAction::UpdateText:
            drawAlertBodyLines(ev.text, true);
            break;
        case core2_monitor::Core2AlertState::EventAction::Ignored:
        default:
            break;
    }
    return true;
}

static void handlePostEtws() {
    String body = g_server.arg("plain");
    Serial.printf("[HTTP] /etws %s\n", body.c_str());
    if (!processIncomingJson(std::string(body.c_str()))) {
        g_server.send(400, "application/json", "{\"ok\":false,\"error\":\"invalid ETWS JSON payload\"}");
        return;
    }
    g_server.send(200, "application/json", "{\"ok\":true}");
}

static void ensureWifiAndServer(int64_t now_ms) {
    if (WIFI_SSID[0] == '\0') return;
    bool connected = (WiFi.status() == WL_CONNECTED);
    if (!connected) {
        if (g_wifi_was_connected) {
            g_wifi_was_connected = false;
            Serial.println("[WIFI] disconnected; will retry");
            if (!g_alert.isActive()) showStandby();
        }
        if (g_last_wifi_try_ms < 0 || (now_ms - g_last_wifi_try_ms) >= kWifiRetryMs) {
            g_last_wifi_try_ms = now_ms;
            Serial.printf("[WIFI] connecting to %s ...\n", WIFI_SSID);
            WiFi.mode(WIFI_STA);
            WiFi.begin(WIFI_SSID, WIFI_PASS);
        }
        return;
    }

    if (!g_server_started) {
        g_server.on("/etws", HTTP_POST, handlePostEtws);
        g_server.begin();
        g_server_started = true;
    }
    if (!g_wifi_was_connected) {
        g_wifi_was_connected = true;
        Serial.printf("[WIFI] connected IP=%s\n", WiFi.localIP().toString().c_str());
        if (!g_alert.isActive()) showStandby();
    }
    g_server.handleClient();
}

void setup() {
    auto cfg = M5.config();
    M5.begin(cfg);
    M5.Display.setTextWrap(false);
    Serial.begin(115200);
    M5.Speaker.setVolume(96);

    pinMode(kUartRxPinA, INPUT_PULLUP);
    Serial2.setRxBufferSize(1024);
    Serial2.begin(kUartBaud, SERIAL_8N1, kUartRxPinA, -1);

    if (WIFI_SSID[0] != '\0') {
        WiFi.mode(WIFI_STA);
        WiFi.begin(WIFI_SSID, WIFI_PASS);
        g_last_wifi_try_ms = g_clock.advance(millis());
        uint32_t t0 = millis();
        while (WiFi.status() != WL_CONNECTED && (millis() - t0) < 10000U) {
            delay(200);
        }
        if (WiFi.status() == WL_CONNECTED) {
            g_server.on("/etws", HTTP_POST, handlePostEtws);
            g_server.begin();
            g_server_started = true;
            g_wifi_was_connected = true;
        }
    }
    showStandby();
}

void loop() {
    M5.update();
    int64_t now_ms = g_clock.advance(millis());
    ensureWifiAndServer(now_ms);

    while (Serial2.available() > 0) {
        int ch = Serial2.read();
        if (ch < 0) break;
        std::string line;
        atom_bridge::LineReader::Status st = g_uart_reader.feed(static_cast<char>(ch), line);
        if (st == atom_bridge::LineReader::LINE_READY) {
            (void)processIncomingJson(line);
        } else if (st == atom_bridge::LineReader::OVERFLOW) {
            Serial.printf("[UART] ERR: line exceeded %u bytes (dropped until newline)\n",
                          static_cast<unsigned>(g_uart_reader.capacity()));
        }
    }
    if (g_alert.isActive()) {
        if (M5.BtnA.wasPressed() || M5.BtnB.wasPressed() || M5.BtnC.wasPressed() || M5.Touch.getCount() > 0) {
            g_alert.onUserMute();
            showStandby();
        } else {
            core2_monitor::Core2AlertState::TickAction tick_act = g_alert.tick(now_ms);
            if (tick_act == core2_monitor::Core2AlertState::TickAction::CutoffStopSpeaker) {
                M5.Speaker.stop();
                M5.Display.setFont(&fonts::efontJA_16);
                M5.Display.setTextColor(TFT_WHITE, TFT_RED);
                M5.Display.setCursor(core2_monitor::kMarginX, 182);
                M5.Display.println("[AUTO-MUTED 30s]");
                Serial.println("[ALARM] 30s safety cutoff -> speaker stopped (visual alert active)");
            } else if (tick_act == core2_monitor::Core2AlertState::TickAction::Beep) {
                M5.Speaker.tone(2800, 220);
            }
        }
    }
    delay(10);
}
