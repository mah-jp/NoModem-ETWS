// SPDX-License-Identifier: AGPL-3.0-or-later
// C++11 (-std=gnu++11) behavioral unit tests for ATOM Lite / Core 2 bridge core logic:
// - XIAO etws_uart <-> parseUartLine exact round-trips
// - Depth-aware RFC 8259 JSON extraction, boolean delimiter checks, UTF-16 surrogates
// - MonotonicClock64 49.7-day uint32_t millis() rollover safety
// - Coalescer grace window & late SIB11 secondary text upgrade with/without {{text}}
// - LedStateTracker priority & timeout transition table
// - processCliCommand equivalence partitions & error messages, httpErrorReason coverage
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include "atom_bridge_core.h"

extern "C" {
#include "etws_decode.h"
#include "etws_uart.h"
#include "test_assert.h"
}

using namespace atom_bridge;

static void test_uart_round_trip_and_ctrl(void) {
    etws_alert_t pri = {};
    pri.message_id = 0x1100U;
    pri.serial_number = 0x4001U;
    pri.category = ETWS_CAT_EARTHQUAKE;
    pri.has_primary = true;
    pri.simulated = true;

    char pri_buf[ETWS_UART_LINE_MAX];
    int np = etws_uart_format_alert(&pri, "primary", pri_buf, sizeof(pri_buf));
    TEST_CHECK(np > 0);

    AlertEvent ev_pri;
    TEST_CHECK(parseUartLine(std::string(pri_buf, static_cast<size_t>(np)), 1000, ev_pri));
    TEST_CHECK(ev_pri.is_etws);
    TEST_EQ_STR(ev_pri.event.c_str(), "primary");
    TEST_EQ_STR(ev_pri.category.c_str(), "EARTHQUAKE");
    TEST_EQ_STR(ev_pri.msg_id.c_str(), "0x1100");
    TEST_EQ_STR(ev_pri.serial.c_str(), "0x4001");
    TEST_CHECK(!ev_pri.is_test && ev_pri.simulated && ev_pri.text.empty());

    etws_alert_t sec = pri;
    sec.has_secondary = true;
    std::snprintf(sec.text_utf8, sizeof(sec.text_utf8), "緊急地震速報 \"テスト\"\n強震\\注意");
    char sec_buf[ETWS_UART_LINE_MAX];
    int ns = etws_uart_format_alert(&sec, "secondary", sec_buf, sizeof(sec_buf));
    TEST_CHECK(ns > 0);

    AlertEvent ev_sec;
    TEST_CHECK(parseUartLine(std::string(sec_buf, static_cast<size_t>(ns)), 1400, ev_sec));
    TEST_CHECK(ev_sec.is_etws);
    TEST_EQ_STR(ev_sec.event.c_str(), "secondary");
    TEST_EQ_STR(ev_sec.text.c_str(), "緊急地震速報 \"テスト\"\n強震\\注意");

    char ctrl_buf[160];
    int nc = etws_uart_format_ctrl("ping", 4242, ctrl_buf, sizeof(ctrl_buf));
    TEST_CHECK(nc > 0);
    AlertEvent ev_ping;
    TEST_CHECK(parseUartLine(std::string(ctrl_buf, static_cast<size_t>(nc)), 2000, ev_ping));
    TEST_CHECK(!ev_ping.is_etws);
    TEST_EQ_STR(ev_ping.event.c_str(), "ping");

    nc = etws_uart_format_ctrl("ack", 5000, ctrl_buf, sizeof(ctrl_buf));
    TEST_CHECK(nc > 0);
    AlertEvent ev_ack;
    TEST_CHECK(parseUartLine(std::string(ctrl_buf, static_cast<size_t>(nc)), 2100, ev_ack));
    TEST_CHECK(!ev_ack.is_etws);
    TEST_EQ_STR(ev_ack.event.c_str(), "ack");

    nc = etws_uart_format_ctrl("hb", 6000, ctrl_buf, sizeof(ctrl_buf));
    TEST_CHECK(nc > 0);
    AlertEvent ev_hb;
    TEST_CHECK(parseUartLine(std::string(ctrl_buf, static_cast<size_t>(nc)), 2200, ev_hb));
    TEST_CHECK(!ev_hb.is_etws);
    TEST_EQ_STR(ev_hb.event.c_str(), "hb");
}

static void test_depth_aware_json_and_bool_delimiters(void) {
    AlertEvent bad;
    TEST_CHECK(!parseUartLine("no json here", 0, bad));
    TEST_CHECK(!parseUartLine("{\"etws\":true}", 0, bad));
    // Trailing garbage directly attached to boolean must be rejected.
    TEST_CHECK(!parseUartLine("{\"etws\":truex,\"category\":\"TEST\"}", 0, bad));
    TEST_CHECK(!parseUartLine("{\"etws\":falsey,\"event\":\"ack\"}", 0, bad));

    bool bval = false;
    TEST_CHECK(!jsonGetBool("{\"etws\":true1}", "etws", bval));
    TEST_CHECK(jsonGetBool("{\"etws\":true}", "etws", bval) && bval);
    TEST_CHECK(jsonGetBool("{\"etws\": false }", "etws", bval) && !bval);

    // Nested object must NOT shadow top-level keys.
    std::string nested =
        "{\"meta\":{\"category\":\"TSUNAMI\",\"etws\":false},\"etws\":true,"
        "\"event\":\"secondary\",\"category\":\"EARTHQUAKE\",\"msg_id\":\"0x1100\","
        "\"serial\":\"0x0009\",\"test\":false,\"simulated\":true,"
        "\"text\":\"fake \\\"category\\\":\\\"J-ALERT\\\" \\u3042 \\uD83D\\uDEA8\"}";
    AlertEvent ev;
    TEST_CHECK(parseUartLine(nested, 0, ev));
    TEST_CHECK(ev.is_etws);
    TEST_EQ_STR(ev.category.c_str(), "EARTHQUAKE");
    TEST_CHECK(!ev.is_test && ev.simulated);
    TEST_CONTAINS(ev.text.c_str(), "あ");
    TEST_CONTAINS(ev.text.c_str(), "🚨");
    TEST_CONTAINS(ev.text.c_str(), "\"category\":\"J-ALERT\"");

    // Top-level key missing while present inside nested object must return false.
    std::string only_nested = "{\"meta\":{\"event\":\"ack\"},\"etws\":false}";
    TEST_CHECK(!parseUartLine(only_nested, 0, bad));

    // \u0000 must NOT embed raw NUL into std::string (mapped to U+FFFD \xEF\xBF\xBD).
    std::string nul_val;
    TEST_CHECK(jsonGetString("{\"text\":\"A\\u0000B\"}", "text", nul_val));
    TEST_EQ_U32(static_cast<uint32_t>(std::strlen(nul_val.c_str())),
                static_cast<uint32_t>(nul_val.size()));
    TEST_EQ_STR(nul_val.c_str(), "A\xEF\xBF\xBD" "B");

    // Unclosed / truncated JSON strings & malformed escapes rejected cleanly.
    std::string truncated;
    TEST_CHECK(!jsonGetString("{\"text\":\"unclosed", "text", truncated));
    TEST_CHECK(!jsonGetString("{\"text\":\"trailing\\", "text", truncated));
    TEST_CHECK(!jsonGetString("{\"text\":\"bad\\u12\"}", "text", truncated));
    TEST_CHECK(!jsonGetString("{\"text\":\"bad\\u12XZ\"}", "text", truncated));

    // Unpaired UTF-16 surrogates map to replacement character U+FFFD.
    std::string lone_hi;
    TEST_CHECK(jsonGetString("{\"text\":\"X\\uD800Y\"}", "text", lone_hi));
    TEST_EQ_STR(lone_hi.c_str(), "X\xEF\xBF\xBD" "Y");
}

static void test_monotonic_rollover_coalescer_and_cooldown(void) {
    MonotonicClock64 clk;
    const uint32_t near_wrap = 0xFFFFFC00U; // 1024 ms before 49.7-day rollover
    int64_t t0 = clk.advance(near_wrap);
    int64_t t1 = clk.advance(near_wrap + 1000U); // +1000 ms (still pre-wrap)
    int64_t t2 = clk.advance(500U);              // wraps past 0 -> +524 ms after t1
    TEST_EQ_I64(t1 - t0, 1000);
    TEST_EQ_I64(t2 - t1, 524);

    // Second rollover across another 2^32 interval
    int64_t t3 = clk.advance(0x80000000U);
    int64_t t4 = clk.advance(100U);
    TEST_CHECK(t4 > t3 && t3 > t2);

    // Primary received 1024 ms before wrap, grace expires 476 ms after wrap (1500 ms total).
    MonotonicClock64 gclk;
    AlertCoalescer col;
    AlertEvent pri;
    pri.is_etws = true; pri.event = "primary"; pri.category = "EARTHQUAKE";
    pri.msg_id = "0x1100"; pri.serial = "0x4010"; pri.simulated = true;

    int64_t g0 = gclk.advance(0xFFFFFC00U);
    col.feedPrimaryOrSecondary(pri, g0);
    AlertEvent out;
    int64_t g1 = gclk.advance(475U); // 1024 + 475 = 1499 ms
    TEST_CHECK(!col.pollReady(g1, out));
    int64_t g2 = gclk.advance(476U); // 1024 + 476 = 1500 ms
    TEST_CHECK(col.pollReady(g2, out));
    TEST_EQ_STR(out.event.c_str(), "primary");
    TEST_CHECK(!out.is_text_upgrade);

    // Cooldown across wraparound
    BridgeConfig cfg;
    cfg.ha_enabled = true;
    cfg.window_enabled = true;
    cfg.start_min = 22 * 60;
    cfg.end_min = 6 * 60;
    cfg.tz_offset_min = 540;
    cfg.cooldown_sec = 30;
    const int64_t night_utc = 1798122600LL; // 2026-12-24 23:30:00 JST

    LastSentInfo sent;
    sent.valid = true;
    sent.mono_ms = g2;
    sent.msg_id = "0x1100";
    sent.serial = "0x4010";
    sent.had_text = false;

    int64_t g3 = gclk.advance(29500U); // +29024 ms
    TEST_EQ_STR(evaluateRules(cfg, pri, night_utc, g3, sent), "COOLDOWN");

    // Late secondary (> 1500 ms after primary fired): sets is_text_upgrade=true
    AlertEvent sec = pri;
    sec.event = "secondary";
    sec.text = "緊急地震速報(遅延到達)";
    col.feedPrimaryOrSecondary(sec, g3);
    TEST_CHECK(col.pollReady(g3, out));
    TEST_CHECK(out.is_text_upgrade);
    TEST_EQ_STR(out.text.c_str(), "緊急地震速報(遅延到達)");

    // With {{text}} in template: bypasses self-cooldown and returns ALLOW
    cfg.ha_tpl = "{\"message\":\"{{text}}\"}";
    TEST_EQ_STR(evaluateRules(cfg, out, night_utc, g3, sent), "ALLOW");

    // Without {{text}} in template: skips duplicate notification cleanly
    cfg.ha_tpl = "{\"entity_id\":\"light.living_room\"}";
    TEST_EQ_STR(evaluateRules(cfg, out, night_utc, g3, sent), "ALREADY_SENT_PRIMARY");

    // Different serial during cooldown is still blocked
    AlertEvent other = out;
    other.serial = "0x4099";
    other.is_text_upgrade = false;
    cfg.ha_tpl = "{\"message\":\"{{text}}\"}";
    TEST_EQ_STR(evaluateRules(cfg, other, night_utc, g3, sent), "COOLDOWN");

    // Duplicate secondary is dropped
    col.feedPrimaryOrSecondary(sec, g3 + 1000);
    TEST_CHECK(!col.pollReady(g3 + 5000, out));
}

static void test_led_state_tracker(void) {
    LedStateTracker led;
    TEST_CHECK(led.evaluate(0, false, false) == LedMode::AmberConnecting);
    TEST_CHECK(led.evaluate(0, true, false)  == LedMode::AmberConnecting);
    TEST_CHECK(led.evaluate(0, true, true)   == LedMode::GreenReady);

    // Skipped daytime alert shows PurpleSkipped (not trapped behind RedAlert)
    led.onSkippedAlert(1000);
    TEST_CHECK(led.evaluate(1000, true, true) == LedMode::PurpleSkipped);
    TEST_CHECK(led.evaluate(5999, true, true) == LedMode::PurpleSkipped);
    TEST_CHECK(led.evaluate(6000, true, true) == LedMode::GreenReady);

    // Ping overrides RedAlert for 1200 ms, then returns to RedAlert
    led.onDispatchedAlert();
    TEST_CHECK(led.isAlertActive());
    TEST_CHECK(led.evaluate(10000, true, true) == LedMode::RedAlert);
    led.onPing(10000);
    TEST_CHECK(led.evaluate(10500, true, true) == LedMode::CyanPing);
    TEST_CHECK(led.evaluate(11200, true, true) == LedMode::RedAlert);

    // Ack clears both alert & skip states
    led.onSkippedAlert(12000);
    led.onAck();
    TEST_CHECK(!led.isAlertActive());
    TEST_CHECK(led.evaluate(12100, true, true) == LedMode::GreenReady);

    // onRuleSkipped() policy vs DISABLED / NO_URL semantics
    TEST_CHECK(isPolicySkipReason("OUT_OF_WINDOW"));
    TEST_CHECK(isPolicySkipReason("TEST_BLOCKED"));
    TEST_CHECK(isPolicySkipReason("TIME_UNKNOWN"));
    TEST_CHECK(isPolicySkipReason("COOLDOWN"));
    TEST_CHECK(!isPolicySkipReason("DISABLED"));
    TEST_CHECK(!isPolicySkipReason("NO_URL"));
    TEST_CHECK(!isPolicySkipReason("ALREADY_SENT_PRIMARY"));
    TEST_CHECK(!isPolicySkipReason(nullptr));

    led.onAck();
    led.onRuleSkipped("DISABLED", 20000, false);
    TEST_CHECK(led.evaluate(20010, true, true) == LedMode::GreenReady);
    TEST_CHECK(!led.isAlertActive());

    led.onRuleSkipped("NO_URL", 21000, true);
    TEST_CHECK(led.isAlertActive());
    TEST_CHECK(led.evaluate(21010, true, true) == LedMode::RedAlert);

    led.onAck();
    led.onRuleSkipped("OUT_OF_WINDOW", 22000, false);
    TEST_CHECK(!led.isAlertActive());
    TEST_CHECK(led.evaluate(22010, true, true) == LedMode::PurpleSkipped);
    TEST_CHECK(led.evaluate(26999, true, true) == LedMode::PurpleSkipped);
    TEST_CHECK(led.evaluate(27000, true, true) == LedMode::GreenReady);
}

static void test_button_tracker(void) {
    ButtonTracker btn;
    MonotonicClock64 clk;

    // Initial idle HIGH
    int64_t t = clk.advance(1000U);
    TEST_CHECK(btn.poll(false, t) == ButtonTracker::Event::None);
    TEST_CHECK(!btn.isPressed());

    // Bounce glitch < 40 ms is ignored
    TEST_CHECK(btn.poll(true, clk.advance(1010U)) == ButtonTracker::Event::None);
    TEST_CHECK(btn.poll(true, clk.advance(1045U)) == ButtonTracker::Event::None);
    TEST_CHECK(!btn.isPressed());
    TEST_CHECK(btn.poll(false, clk.advance(1049U)) == ButtonTracker::Event::None);
    TEST_CHECK(btn.poll(false, clk.advance(1100U)) == ButtonTracker::Event::None);

    // Valid short press (< 1000 ms) emits Short once upon debounced release
    TEST_CHECK(btn.poll(true, clk.advance(1200U)) == ButtonTracker::Event::None);
    TEST_CHECK(btn.poll(true, clk.advance(1240U)) == ButtonTracker::Event::None);
    TEST_CHECK(btn.isPressed());
    TEST_CHECK(btn.poll(false, clk.advance(1500U)) == ButtonTracker::Event::None);
    TEST_CHECK(btn.poll(false, clk.advance(1539U)) == ButtonTracker::Event::None);
    TEST_CHECK(btn.poll(false, clk.advance(1540U)) == ButtonTracker::Event::Short);
    TEST_CHECK(!btn.isPressed());
    TEST_CHECK(btn.poll(false, clk.advance(1600U)) == ButtonTracker::Event::None);

    // Dead-zone (1000..1999 ms) emits neither Short nor Long
    TEST_CHECK(btn.poll(true, clk.advance(2000U)) == ButtonTracker::Event::None);
    TEST_CHECK(btn.poll(true, clk.advance(2040U)) == ButtonTracker::Event::None);
    TEST_CHECK(btn.poll(true, clk.advance(3500U)) == ButtonTracker::Event::None);
    TEST_CHECK(btn.poll(false, clk.advance(3540U)) == ButtonTracker::Event::None);
    TEST_CHECK(btn.poll(false, clk.advance(3580U)) == ButtonTracker::Event::None);

    // Long press (>= 2000 ms) across 0xFFFFFFFF rollover fires once while held + 1500 ms post-long guard
    ButtonTracker wbtn;
    MonotonicClock64 wclk;
    TEST_CHECK(wbtn.poll(false, wclk.advance(0xFFFFFC00U)) == ButtonTracker::Event::None);
    TEST_CHECK(wbtn.poll(true, wclk.advance(0xFFFFFE00U)) == ButtonTracker::Event::None);
    TEST_CHECK(wbtn.poll(true, wclk.advance(0xFFFFFE28U)) == ButtonTracker::Event::None); // +40ms debounced
    TEST_CHECK(wbtn.isPressed());
    TEST_CHECK(wbtn.poll(true, wclk.advance(1500U)) == ButtonTracker::Event::None);      // 1972 ms held
    TEST_CHECK(wbtn.poll(true, wclk.advance(1528U)) == ButtonTracker::Event::Long);      // 2000 ms held
    TEST_CHECK(wbtn.poll(true, wclk.advance(2000U)) == ButtonTracker::Event::None);      // held longer -> no repeat
    TEST_CHECK(wbtn.poll(false, wclk.advance(2100U)) == ButtonTracker::Event::None);
    TEST_CHECK(wbtn.poll(false, wclk.advance(2140U)) == ButtonTracker::Event::None);     // release -> guard until +1500ms

    // Chatter inside 1500 ms post-long guard is suppressed
    TEST_CHECK(wbtn.poll(true, wclk.advance(2300U)) == ButtonTracker::Event::None);
    TEST_CHECK(wbtn.poll(true, wclk.advance(2340U)) == ButtonTracker::Event::None);
    TEST_CHECK(wbtn.poll(false, wclk.advance(2450U)) == ButtonTracker::Event::None);
    TEST_CHECK(wbtn.poll(false, wclk.advance(2490U)) == ButtonTracker::Event::None);

    // Short press after 1500 ms post-long guard expires succeeds
    TEST_CHECK(wbtn.poll(true, wclk.advance(3700U)) == ButtonTracker::Event::None);
    TEST_CHECK(wbtn.poll(true, wclk.advance(3740U)) == ButtonTracker::Event::None);
    TEST_CHECK(wbtn.poll(false, wclk.advance(3840U)) == ButtonTracker::Event::None);
    TEST_CHECK(wbtn.poll(false, wclk.advance(3880U)) == ButtonTracker::Event::Short);
}

static void test_line_reader(void) {
    LineReader lr(8);
    std::string out;

    // Empty lines ignored; \n and \r\n both yield clean lines
    TEST_CHECK(lr.feed('\n', out) == LineReader::NONE);
    TEST_CHECK(lr.feed('\r', out) == LineReader::NONE);
    TEST_CHECK(lr.feed('\n', out) == LineReader::NONE);

    const char *s1 = "abc\r\n";
    for (size_t i = 0; s1[i]; i++) {
        LineReader::Status st = lr.feed(s1[i], out);
        TEST_CHECK(st == (s1[i] == '\n' ? LineReader::LINE_READY : LineReader::NONE));
    }
    TEST_EQ_STR(out.c_str(), "abc");

    // Exact capacity (8 bytes) succeeds cleanly
    const char *s_exact = "12345678\n";
    for (size_t i = 0; s_exact[i]; i++) {
        LineReader::Status st = lr.feed(s_exact[i], out);
        TEST_CHECK(st == (s_exact[i] == '\n' ? LineReader::LINE_READY : LineReader::NONE));
    }
    TEST_EQ_STR(out.c_str(), "12345678");

    // Oversized line (> 8 bytes) enters drop_until_nl and emits OVERFLOW once at '\n'
    const char *s_over = "123456789ABCDEF";
    for (size_t i = 0; s_over[i]; i++) {
        TEST_CHECK(lr.feed(s_over[i], out) == LineReader::NONE);
    }
    TEST_CHECK(lr.isDropping());
    TEST_CHECK(lr.feed('\n', out) == LineReader::OVERFLOW);
    TEST_CHECK(!lr.isDropping());
    TEST_CHECK(out.empty());

    // Very next valid line after overflow is received cleanly without truncation/split
    const char *s_next = "{\"etws\":false,\"event\":\"ack\"}\n";
    LineReader lr1024(1024);
    for (size_t i = 0; s_next[i]; i++) {
        LineReader::Status st = lr1024.feed(s_next[i], out);
        TEST_CHECK(st == (s_next[i] == '\n' ? LineReader::LINE_READY : LineReader::NONE));
    }
    TEST_EQ_STR(out.c_str(), "{\"etws\":false,\"event\":\"ack\"}");

    // Also on the 8-byte reader itself, the very next valid <=8-byte line succeeds
    const char *s_ok_after = "status\n";
    for (size_t i = 0; s_ok_after[i]; i++) {
        LineReader::Status st = lr.feed(s_ok_after[i], out);
        TEST_CHECK(st == (s_ok_after[i] == '\n' ? LineReader::LINE_READY : LineReader::NONE));
    }
    TEST_EQ_STR(out.c_str(), "status");

    // Raw NUL bytes inside a stream are filtered out cleanly so c_str() never truncates
    const char nul_stream[] = {'d', 'e', 'f', '\0', 'g', 'h', 'i', '\n'};
    for (size_t i = 0; i < sizeof(nul_stream); i++) {
        LineReader::Status st = lr1024.feed(nul_stream[i], out);
        TEST_CHECK(st == (i == sizeof(nul_stream) - 1U ? LineReader::LINE_READY : LineReader::NONE));
    }
    TEST_EQ_STR(out.c_str(), "defghi");
    TEST_EQ_U32(static_cast<uint32_t>(out.size()), static_cast<uint32_t>(std::strlen(out.c_str())));
}

static void test_rules_time_windows_and_cli(void) {
    BridgeConfig cfg;
    TEST_CHECK(cfg.window_enabled && cfg.start_min == 18 * 60 && cfg.end_min == 8 * 60);
    std::string ssid, pass;
    const int64_t jst_2330 = 1798122600LL; // 2026-12-24 23:30:00 JST

    // Default active window 18:00..08:00 JST (daytime skip 08:00..18:00 JST)
    {
        BridgeConfig def_cfg;
        def_cfg.ha_enabled = true;
        AlertEvent ev;
        ev.is_etws = true; ev.event = "secondary"; ev.category = "EARTHQUAKE";
        TEST_EQ_STR(evaluateRules(def_cfg, ev, jst_2330 + 30540, 1000, false, 0), "ALLOW");         // 07:59 JST
        TEST_EQ_STR(evaluateRules(def_cfg, ev, jst_2330 + 30600, 1000, false, 0), "OUT_OF_WINDOW"); // 08:00 JST
        TEST_EQ_STR(evaluateRules(def_cfg, ev, jst_2330 + 66540, 1000, false, 0), "OUT_OF_WINDOW"); // 17:59 JST
        TEST_EQ_STR(evaluateRules(def_cfg, ev, jst_2330 + 66600, 1000, false, 0), "ALLOW");         // 18:00 JST
    }

    const std::string iso_jst = formatIsoTime(jst_2330, 540);
    TEST_EQ_STR(iso_jst.c_str(), "2026-12-24T23:30:00+09:00");
    const std::string iso_unk = formatIsoTime(0, 540);
    TEST_EQ_STR(iso_unk.c_str(), "unknown");

    // CLI positive & negative equivalence partitions
    CliResult r = processCliCommand("wifi HomeSSID SecretPass", cfg, ssid, pass);
    TEST_CHECK(r.ok && r.save_needed && r.wifi_reconnect);
    TEST_EQ_STR(ssid.c_str(), "HomeSSID");
    TEST_EQ_STR(pass.c_str(), "SecretPass");
    TEST_CHECK(r.message.find("SecretPass") == std::string::npos);

    r = processCliCommand("ha url ftp://bad.example/api", cfg, ssid, pass);
    TEST_CHECK(!r.ok && !r.save_needed);
    TEST_CONTAINS(r.message.c_str(), "http://");

    r = processCliCommand("ha url http://192.168.1.50:8123/api/services/light/turn_on", cfg, ssid, pass);
    TEST_CHECK(r.ok && r.save_needed);

    r = processCliCommand("ha tpl not-json", cfg, ssid, pass);
    TEST_CHECK(!r.ok && !r.save_needed);
    TEST_CONTAINS(r.message.c_str(), "{");

    r = processCliCommand("ha tpl {\"msg\":\"{{text}}\"}", cfg, ssid, pass);
    TEST_CHECK(r.ok && r.save_needed);

    r = processCliCommand("url2 invalid://host", cfg, ssid, pass);
    TEST_CHECK(!r.ok);
    r = processCliCommand("url2 http://192.168.1.80/etws", cfg, ssid, pass);
    TEST_CHECK(r.ok && r.save_needed);
    TEST_EQ_STR(cfg.url2.c_str(), "http://192.168.1.80/etws");
    r = processCliCommand("url2 off", cfg, ssid, pass);
    TEST_CHECK(r.ok && cfg.url2.empty());

    r = processCliCommand("window on 25:00 06:00", cfg, ssid, pass);
    TEST_CHECK(!r.ok);
    r = processCliCommand("window on 22:00 06:00", cfg, ssid, pass);
    TEST_CHECK(r.ok && cfg.window_enabled && cfg.start_min == 1320 && cfg.end_min == 360);

    r = processCliCommand("cooldown -5", cfg, ssid, pass);
    TEST_CHECK(!r.ok);
    r = processCliCommand("cooldown 99999", cfg, ssid, pass);
    TEST_CHECK(!r.ok);
    r = processCliCommand("cooldown 45", cfg, ssid, pass);
    TEST_CHECK(r.ok && cfg.cooldown_sec == 45U);

    r = processCliCommand("allow_no_time 1", cfg, ssid, pass);
    TEST_CHECK(r.ok && cfg.allow_when_no_time);
    r = processCliCommand("allow_no_time 2", cfg, ssid, pass);
    TEST_CHECK(!r.ok);

    r = processCliCommand("ha enable 1", cfg, ssid, pass);
    TEST_CHECK(r.ok && cfg.ha_enabled);

    r = processCliCommand("bogus", cfg, ssid, pass);
    TEST_CHECK(!r.ok);
    TEST_CONTAINS(r.message.c_str(), "unknown command");

    // Verify allow_no_time affects unknown-time rule evaluation
    AlertEvent ev;
    ev.is_etws = true; ev.event = "secondary"; ev.category = "EARTHQUAKE";
    TEST_EQ_STR(evaluateRules(cfg, ev, 0, 1000, false, 0), "ALLOW");
    cfg.allow_when_no_time = false;
    TEST_EQ_STR(evaluateRules(cfg, ev, 0, 1000, false, 0), "TIME_UNKNOWN");
    TEST_EQ_STR(evaluateRules(cfg, ev, jst_2330, 1000, false, 0), "ALLOW");
    TEST_EQ_STR(evaluateRules(cfg, ev, jst_2330 + 23400, 1000, false, 0), "OUT_OF_WINDOW");

    // 24h window (start == end) allows across all hours
    cfg.start_min = 600;
    cfg.end_min = 600;
    TEST_EQ_STR(evaluateRules(cfg, ev, jst_2330, 1000, false, 0), "ALLOW");
    TEST_EQ_STR(evaluateRules(cfg, ev, jst_2330 + 23400, 1000, false, 0), "ALLOW");

    // Daytime window (start < end: 09:00..17:00)
    cfg.start_min = 9 * 60;
    cfg.end_min = 17 * 60;
    TEST_EQ_STR(evaluateRules(cfg, ev, jst_2330 + 34140, 1000, false, 0), "OUT_OF_WINDOW"); // 08:59 JST
    TEST_EQ_STR(evaluateRules(cfg, ev, jst_2330 + 34200, 1000, false, 0), "ALLOW");         // 09:00 JST
    TEST_EQ_STR(evaluateRules(cfg, ev, jst_2330 + 62940, 1000, false, 0), "ALLOW");         // 16:59 JST
    TEST_EQ_STR(evaluateRules(cfg, ev, jst_2330 + 63000, 1000, false, 0), "OUT_OF_WINDOW"); // 17:00 JST

    // Cooldown vs window priority: out-of-window during active cooldown returns OUT_OF_WINDOW, not COOLDOWN
    cfg.cooldown_sec = 60;
    TEST_EQ_STR(evaluateRules(cfg, ev, jst_2330, 10000, true, 5000), "OUT_OF_WINDOW");      // 23:30 JST (outside 09..17)
    TEST_EQ_STR(evaluateRules(cfg, ev, jst_2330 + 34200, 10000, true, 5000), "COOLDOWN");   // 09:00 JST (inside 09..17)

    // Negative timezone offset (-300 = EST -05:00): 2026-12-24 23:30 JST == 2026-12-24 09:30 EST
    cfg.tz_offset_min = -300;
    cfg.start_min = 9 * 60;
    cfg.end_min = 17 * 60;
    TEST_EQ_STR(evaluateRules(cfg, ev, jst_2330, 100000, false, 0), "ALLOW");
    const std::string iso_est = formatIsoTime(jst_2330, -300);
    TEST_EQ_STR(iso_est.c_str(), "2026-12-24T09:30:00-05:00");
    // Overnight EST check: 2026-12-24 03:30 UTC => 2026-12-23 22:30 EST (negative day wrap)
    const int64_t utc_0330 = 1798083000LL;
    const std::string iso_est_prev = formatIsoTime(utc_0330, -300);
    TEST_EQ_STR(iso_est_prev.c_str(), "2026-12-23T22:30:00-05:00");
    cfg.start_min = 22 * 60;
    cfg.end_min = 6 * 60;
    TEST_EQ_STR(evaluateRules(cfg, ev, utc_0330, 100000, false, 0), "ALLOW");

    // Payload template: single-pass injection protection, unknown {{placeholder}}, JSON escaping
    ev.msg_id = "0x1100"; ev.serial = "0x4001"; ev.text = "東京\"強震\"\n注意\\x\x01";
    ev.simulated = true;
    std::string body = renderPayload("{\"t\":\"{{text}}\",\"ts\":\"{{time_iso}}\",\"u\":\"{{unknown}}\"}",
                                     ev, jst_2330, 540);
    TEST_CONTAINS(body.c_str(), "東京\\\"強震\\\"\\n注意\\\\x\\u0001");
    TEST_CONTAINS(body.c_str(), "2026-12-24T23:30:00+09:00");
    TEST_CONTAINS(body.c_str(), "\"u\":\"{{unknown}}\"");

    ev.text = "{{msg_id}} and {{time_iso}}";
    std::string inj = renderPayload("{\"t\":\"{{text}}\",\"id\":\"{{msg_id}}\",\"ts\":\"{{time_iso}}\"}",
                                    ev, jst_2330, 540);
    TEST_EQ_STR(inj.c_str(),
                "{\"t\":\"{{msg_id}} and {{time_iso}}\",\"id\":\"0x1100\",\"ts\":\"2026-12-24T23:30:00+09:00\"}");
    const std::string r0 = redactSecret("");
    TEST_EQ_STR(r0.c_str(), "(empty)");
    const std::string r4 = redactSecret("abcd");
    TEST_EQ_STR(r4.c_str(), "****");
    const std::string rlong = redactSecret("eyJhbGciOiJIUzI1NiJ91234");
    TEST_EQ_STR(rlong.c_str(), "****1234");

    // HTTP error reason mapping
    TEST_CONTAINS(httpErrorReason(-101), "Wi-Fi");
    TEST_CONTAINS(httpErrorReason(-102), "URL");
    TEST_CONTAINS(httpErrorReason(-1), "refused");
    TEST_CONTAINS(httpErrorReason(-11), "timeout");
    TEST_CONTAINS(httpErrorReason(401), "token");
    TEST_CONTAINS(httpErrorReason(404), "url");
    TEST_CONTAINS(httpErrorReason(500), "server");
    TEST_EQ_STR(httpErrorReason(200), "OK");

    // isHttpUrl(), parseHhMm(), sanitizeConfig(), templateUsesText(), buildFullAlertJson()
    TEST_CHECK(isHttpUrl("http://192.168.1.10:8123/api"));
    TEST_CHECK(isHttpUrl("https://ha.example/hook"));
    TEST_CHECK(!isHttpUrl("http://"));
    TEST_CHECK(!isHttpUrl("https:///path"));
    TEST_CHECK(!isHttpUrl("http://:8123"));
    TEST_CHECK(!isHttpUrl("http://host\tpath"));
    std::string url_191 = std::string("http://h/") + std::string(191U - 9U, 'a');
    TEST_EQ_U32(static_cast<uint32_t>(url_191.size()), 191U);
    TEST_CHECK(isHttpUrl(url_191));
    TEST_CHECK(!isHttpUrl(url_191 + "b"));

    uint16_t hhmm = 0;
    TEST_CHECK(!parseHhMm("4294967306:00", hhmm));
    TEST_CHECK(!parseHhMm("009:05", hhmm));
    TEST_CHECK(!parseHhMm("09:005", hhmm));
    TEST_CHECK(parseHhMm("09:05", hhmm) && hhmm == 545U);

    BridgeConfig dirty;
    dirty.ha_enabled = true;
    dirty.ha_url = "ftp://invalid.host/hook";
    dirty.url2 = "http://:8123";
    dirty.ha_tpl = "not-json";
    dirty.start_min = 1500U;
    dirty.end_min = 2880U;
    dirty.tz_offset_min = -999;
    dirty.cooldown_sec = 999999U;
    sanitizeConfig(dirty);
    TEST_CHECK(!dirty.ha_enabled);
    TEST_CHECK(dirty.ha_url.empty());
    TEST_CHECK(dirty.url2.empty());
    TEST_EQ_STR(dirty.ha_tpl.c_str(), "{\"entity_id\":\"light.living_room\"}");
    TEST_EQ_U32(dirty.start_min, 60U);
    TEST_EQ_U32(dirty.end_min, 0U);
    TEST_EQ_INT(dirty.tz_offset_min, -720);
    TEST_EQ_U32(dirty.cooldown_sec, 86400U);

    TEST_CHECK(templateUsesText("{\"m\":\"{{text}}\"}"));
    TEST_CHECK(!templateUsesText("{\"entity_id\":\"light.living_room\"}"));

    ev.event = "secondary";
    ev.category = "EARTHQUAKE";
    ev.msg_id = "0x1100";
    ev.serial = "0x4001";
    ev.is_test = false;
    ev.simulated = true;
    ev.text = "東京\"強震\"";
    std::string full_json = buildFullAlertJson(ev, jst_2330, 540);
    TEST_CONTAINS(full_json.c_str(), "\"etws\":true");
    TEST_CONTAINS(full_json.c_str(), "\"event\":\"secondary\"");
    TEST_CONTAINS(full_json.c_str(), "\"time_iso\":\"2026-12-24T23:30:00+09:00\"");
    TEST_CONTAINS(full_json.c_str(), "\"text\":\"東京\\\"強震\\\"\"");

    // Additional processCliCommand() paths: help, ?, status, ack, test, sim, empty wifi, ha token, window off, allow_test
    BridgeConfig cli_cfg;
    r = processCliCommand("help", cli_cfg, ssid, pass);
    TEST_CHECK(r.ok && r.print_help && !r.save_needed);
    r = processCliCommand("?", cli_cfg, ssid, pass);
    TEST_CHECK(r.ok && r.print_help);
    r = processCliCommand("status", cli_cfg, ssid, pass);
    TEST_CHECK(r.ok && r.print_status);
    r = processCliCommand("ack", cli_cfg, ssid, pass);
    TEST_CHECK(r.ok && r.trigger_ack);
    r = processCliCommand("test", cli_cfg, ssid, pass);
    TEST_CHECK(r.ok && r.trigger_test);
    r = processCliCommand("sim", cli_cfg, ssid, pass);
    TEST_CHECK(r.ok && r.trigger_sim);
    r = processCliCommand("wifi   ", cli_cfg, ssid, pass);
    TEST_CHECK(!r.ok && !r.save_needed);
    r = processCliCommand("ha token my-secret-token-1234", cli_cfg, ssid, pass);
    TEST_CHECK(r.ok && r.save_needed);
    TEST_EQ_STR(cli_cfg.ha_bearer.c_str(), "my-secret-token-1234");
    TEST_CHECK(r.message.find("my-secret-token") == std::string::npos);
    TEST_CONTAINS(r.message.c_str(), "****1234");
    r = processCliCommand("window off", cli_cfg, ssid, pass);
    TEST_CHECK(r.ok && r.save_needed && !cli_cfg.window_enabled);
    r = processCliCommand("allow_test 0", cli_cfg, ssid, pass);
    TEST_CHECK(r.ok && r.save_needed && !cli_cfg.allow_test);
    r = processCliCommand("allow_test 2", cli_cfg, ssid, pass);
    TEST_CHECK(!r.ok);
}

static void test_ack_pulse_tracker(void) {
    AckPulseTracker ack;
    TEST_CHECK(!ack.isActive());
    TEST_CHECK(!ack.isLow(0));
    ack.trigger(1000);
    TEST_CHECK(ack.isActive());
    TEST_CHECK(ack.isLow(1000));
    TEST_CHECK(ack.isLow(1499));
    // Re-trigger while active extends pulse cleanly to 1200 + 500 = 1700 ms.
    ack.trigger(1200);
    TEST_CHECK(ack.isLow(1500));
    TEST_CHECK(ack.isLow(1699));
    TEST_CHECK(!ack.isLow(1700));
    TEST_CHECK(!ack.isActive());

    // 120 ms PONG pulse duration and non-truncation of longer active ACK pulse.
    ack.triggerDuration(2000, AckPulseTracker::kPongPulseMs);
    TEST_CHECK(ack.isLow(2119));
    TEST_CHECK(!ack.isLow(2120));
    ack.trigger(3000); // 3000..3500
    ack.triggerDuration(3050, AckPulseTracker::kPongPulseMs); // would end at 3170 < 3500
    TEST_CHECK(ack.isLow(3499));
    TEST_CHECK(!ack.isLow(3500));
}

static void test_coalescer_order_and_cancel(void) {
    AlertCoalescer col;
    AlertEvent out;

    // 1. Secondary arriving BEFORE primary fires immediately without upgrade flag,
    //    and subsequent duplicate primary is suppressed cleanly.
    AlertEvent sec;
    sec.is_etws = true; sec.event = "secondary"; sec.category = "TSUNAMI";
    sec.msg_id = "0x1101"; sec.serial = "0x5001"; sec.text = "津波警報";
    col.feedPrimaryOrSecondary(sec, 1000);
    TEST_CHECK(col.pollReady(1000, out));
    TEST_EQ_STR(out.event.c_str(), "secondary");
    TEST_CHECK(!out.is_text_upgrade);
    TEST_EQ_STR(out.text.c_str(), "津波警報");

    AlertEvent late_pri = sec;
    late_pri.event = "primary"; late_pri.text.clear();
    col.feedPrimaryOrSecondary(late_pri, 1200);
    TEST_CHECK(!col.pollReady(5000, out));

    // 2. clearPending() cancels pending primary inside grace window
    AlertEvent pri2;
    pri2.is_etws = true; pri2.event = "primary"; pri2.category = "EARTHQUAKE";
    pri2.msg_id = "0x1100"; pri2.serial = "0x5002";
    col.feedPrimaryOrSecondary(pri2, 10000);
    TEST_CHECK(!col.pollReady(10500, out));
    col.clearPending();
    TEST_CHECK(!col.pollReady(12000, out));

    // 3. Secondary upgrade after grace window sets is_text_upgrade = true
    AlertEvent pri3 = pri2;
    pri3.serial = "0x5003";
    col.feedPrimaryOrSecondary(pri3, 20000);
    TEST_CHECK(col.pollReady(21500, out));
    TEST_CHECK(!out.is_text_upgrade);
    AlertEvent sec3 = pri3;
    sec3.event = "secondary";
    sec3.text = "詳細テキスト";
    col.feedPrimaryOrSecondary(sec3, 22000);
    TEST_CHECK(col.pollReady(22000, out));
    TEST_CHECK(out.is_text_upgrade);
    TEST_EQ_STR(out.text.c_str(), "詳細テキスト");

    // 4. 8-slot pending queue: two concurrent distinct alerts preserved in order,
    //    secondary matches its own queued slot (not the other slot).
    AlertCoalescer qcol;
    AlertEvent a1;
    a1.is_etws = true; a1.event = "primary"; a1.category = "EARTHQUAKE";
    a1.msg_id = "0x1100"; a1.serial = "0x6001";
    AlertEvent a2 = a1;
    a2.category = "TSUNAMI"; a2.msg_id = "0x1101"; a2.serial = "0x6002";

    qcol.feedPrimaryOrSecondary(a1, 1000);
    qcol.feedPrimaryOrSecondary(a2, 1100);
    TEST_EQ_U32(static_cast<uint32_t>(qcol.pendingCount()), 2U);

    // Secondary for a2 arrives at 1200 -> upgrades a2 immediately while a1 remains waiting
    AlertEvent a2_sec = a2;
    a2_sec.event = "secondary"; a2_sec.text = "第2アラート";
    qcol.feedPrimaryOrSecondary(a2_sec, 1200);
    TEST_CHECK(qcol.pollReady(1200, out));
    TEST_EQ_STR(out.serial.c_str(), "0x6002");
    TEST_EQ_STR(out.text.c_str(), "第2アラート");
    TEST_CHECK(!out.is_text_upgrade);
    TEST_EQ_U32(static_cast<uint32_t>(qcol.pendingCount()), 1U);

    // a1 fires at 1000 + 1500 = 2500
    TEST_CHECK(!qcol.pollReady(2499, out));
    TEST_CHECK(qcol.pollReady(2500, out));
    TEST_EQ_STR(out.serial.c_str(), "0x6001");
    TEST_EQ_U32(static_cast<uint32_t>(qcol.pendingCount()), 0U);

    // 5. Queue-full boundary (kPendingCap == 8): 9th distinct alert evicts earliest-firing slot (0x7000)
    AlertCoalescer fullcol;
    for (int i = 0; i < 8; i++) {
        AlertEvent p = a1;
        char sn[16];
        std::snprintf(sn, sizeof(sn), "0x70%02X", i);
        p.serial = sn;
        fullcol.feedPrimaryOrSecondary(p, 10000 + i * 10);
    }
    TEST_EQ_U32(static_cast<uint32_t>(fullcol.pendingCount()), 8U);

    AlertEvent p9 = a1;
    p9.serial = "0x7008";
    fullcol.feedPrimaryOrSecondary(p9, 10080);
    TEST_EQ_U32(static_cast<uint32_t>(fullcol.pendingCount()), 8U);

    std::vector<std::string> emitted;
    while (fullcol.pollReady(20000, out)) {
        emitted.push_back(out.serial);
    }
    TEST_EQ_U32(static_cast<uint32_t>(emitted.size()), 8U);
    TEST_EQ_STR(emitted[0].c_str(), "0x7001"); // 0x7000 evicted as earliest-firing
    TEST_EQ_STR(emitted[7].c_str(), "0x7008");
}

int main() {
    test_uart_round_trip_and_ctrl();
    test_depth_aware_json_and_bool_delimiters();
    test_monotonic_rollover_coalescer_and_cooldown();
    test_coalescer_order_and_cancel();
    test_led_state_tracker();
    test_button_tracker();
    test_line_reader();
    test_ack_pulse_tracker();
    test_rules_time_windows_and_cli();
    std::puts("ATOM Lite bridge core C++11 tests PASSED");
    return 0;
}
