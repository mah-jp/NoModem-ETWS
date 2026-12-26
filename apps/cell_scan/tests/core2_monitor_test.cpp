// SPDX-License-Identifier: AGPL-3.0-or-later
// C++11 (-std=gnu++11) behavioral unit tests for M5Stack Core 2 ETWS monitor core logic:
// - utf8SeqLen strict RFC 3629 validation (overlong, surrogates, > U+10FFFF, truncated)
// - wrapAlertLines width-aware wrapping (atomic half-width kana + dakuten/handakuten,
//   trailing-whitespace lookahead before "...", <= 5 lines bound)
// - buildHeaderBadge ([SIM], [TEST], precedence, truncation)
// - Core2AlertState (primary arm, secondary in-place update without timer reset or re-arming mute,
//   ack clear, 30 s speaker safety cutoff)
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include "core2_monitor_core.h"

extern "C" {
#include "test_assert.h"
}

using namespace atom_bridge;
using namespace core2_monitor;

static void test_utf8_seq_len(void) {
    uint32_t cp = 0;

    // Empty / out-of-bounds
    TEST_EQ_U32(static_cast<uint32_t>(utf8SeqLen("", 0, cp)), 0U);
    TEST_EQ_U32(cp, 0xFFFDU);
    TEST_EQ_U32(static_cast<uint32_t>(utf8SeqLen("A", 1, cp)), 0U);

    // Valid 1, 2, 3, 4-byte sequences + boundaries
    TEST_EQ_U32(static_cast<uint32_t>(utf8SeqLen("A", 0, cp)), 1U);
    TEST_EQ_U32(cp, 'A');
    TEST_EQ_U32(static_cast<uint32_t>(utf8SeqLen("\xC3\xA9", 0, cp)), 2U); // U+00E9
    TEST_EQ_U32(cp, 0x00E9U);
    TEST_EQ_U32(static_cast<uint32_t>(utf8SeqLen("\xE0\xA0\x80", 0, cp)), 3U); // U+0800
    TEST_EQ_U32(cp, 0x0800U);
    TEST_EQ_U32(static_cast<uint32_t>(utf8SeqLen("\xE3\x81\x82", 0, cp)), 3U); // あ U+3042
    TEST_EQ_U32(cp, 0x3042U);
    TEST_EQ_U32(static_cast<uint32_t>(utf8SeqLen("\xED\x9F\xBF", 0, cp)), 3U); // U+D7FF
    TEST_EQ_U32(cp, 0xD7FFU);
    TEST_EQ_U32(static_cast<uint32_t>(utf8SeqLen("\xEE\x80\x80", 0, cp)), 3U); // U+E000
    TEST_EQ_U32(cp, 0xE000U);
    TEST_EQ_U32(static_cast<uint32_t>(utf8SeqLen("\xF0\x9F\x9A\xA8", 0, cp)), 4U); // 🚨 U+1F6A8
    TEST_EQ_U32(cp, 0x1F6A8U);
    TEST_EQ_U32(static_cast<uint32_t>(utf8SeqLen("\xF4\x8F\xBF\xBF", 0, cp)), 4U); // U+10FFFF
    TEST_EQ_U32(cp, 0x10FFFFU);

    // Invalid sequences: overlong, surrogates U+D800..U+DFFF, > U+10FFFF, bad/missing continuation
    const char *bad_seqs[] = {
        "\x80",                 // stray continuation
        "\xC0\xAF",             // overlong 2-byte
        "\xC1\xBF",             // overlong 2-byte
        "\xC2\x20",             // bad continuation in 2-byte
        "\xC2",                 // truncated 2-byte
        "\xE0\x9F\xBF",         // overlong 3-byte
        "\xE1\x80\x20",         // bad continuation in 3-byte
        "\xE1\x80",             // truncated 3-byte
        "\xED\xA0\x80",         // surrogate U+D800
        "\xED\xBF\xBF",         // surrogate U+DFFF
        "\xF0\x8F\xBF\xBF",     // overlong 4-byte
        "\xF4\x90\x80\x80",     // > U+10FFFF
        "\xF5\x80\x80\x80",     // invalid lead >= 0xF5
        "\xF1\x80\x80\x20",     // bad continuation in 4-byte
        "\xF1\x80\x80",         // truncated 4-byte
    };
    for (size_t i = 0; i < sizeof(bad_seqs) / sizeof(bad_seqs[0]); i++) {
        cp = 0;
        size_t len = utf8SeqLen(std::string(bad_seqs[i]), 0, cp);
        TEST_EQ_U32(static_cast<uint32_t>(len), 1U);
        TEST_EQ_U32(cp, 0xFFFDU);
    }
}

static void test_wrap_alert_lines(void) {
    // 1. Atomic half-width kana + combining dakuten/handakuten (ｶﾞ, ﾊﾟ) not split across lines.
    //    Width = 32 px (4 ASCII slots = 32 px): "ABC" (24 px) + "ｶﾞ" (16 px) = 40 px > 32 px
    //    -> "ABC" stays on line 0, "ｶﾞ" moves intact to line 1!
    std::string dakuten = "ABC\xEF\xBD\xB6\xEF\xBE\x9E" "D"; // ABC + ｶﾞ + D
    std::vector<std::string> lines = wrapAlertLines(dakuten, 32, 5);
    TEST_EQ_U32(static_cast<uint32_t>(lines.size()), 2U);
    TEST_EQ_STR(lines[0].c_str(), "ABC");
    TEST_EQ_STR(lines[1].c_str(), "\xEF\xBD\xB6\xEF\xBE\x9E" "D");

    // Handakuten ﾊﾟ at boundary too
    std::string handakuten = "ABC\xEF\xBE\x8A\xEF\xBE\x9F";
    lines = wrapAlertLines(handakuten, 32, 5);
    TEST_EQ_U32(static_cast<uint32_t>(lines.size()), 2U);
    TEST_EQ_STR(lines[0].c_str(), "ABC");
    TEST_EQ_STR(lines[1].c_str(), "\xEF\xBE\x8A\xEF\xBE\x9F");

    // 2. Trailing whitespace lookahead before "...":
    //    On last line (max_lines=2, width=48 px = 6 chars), "ABCDEF\n123   \n   "
    //    has ONLY whitespace after line 2 -> stops cleanly without spurious "..."!
    lines = wrapAlertLines("ABCDEF\n123   \n   ", 48, 2);
    TEST_EQ_U32(static_cast<uint32_t>(lines.size()), 2U);
    TEST_EQ_STR(lines[0].c_str(), "ABCDEF");
    TEST_EQ_STR(lines[1].c_str(), "123");

    //    When line 2 has "12   " followed by non-ws "999999", trailing spaces are trimmed before "..."
    lines = wrapAlertLines("ABCDEF\n12   999999", 48, 2);
    TEST_EQ_U32(static_cast<uint32_t>(lines.size()), 2U);
    TEST_EQ_STR(lines[1].c_str(), "12...");

    //    Line 2 exact fit with trailing spaces "123456   " (visible 48 px <= 48 px) fits WITHOUT "..."
    lines = wrapAlertLines("ABCDEF\n123456   ", 48, 2);
    TEST_EQ_U32(static_cast<uint32_t>(lines.size()), 2U);
    TEST_EQ_STR(lines[1].c_str(), "123456");

    // 3. <= 5 lines bound on default kBodyMaxWidthPx (292 px): 6 lines of text -> capped at 5 with "..."
    std::string six_lines = "L1\nL2\nL3\nL4\nL5\nL6";
    lines = wrapAlertLines(six_lines);
    TEST_EQ_U32(static_cast<uint32_t>(lines.size()), 5U);
    TEST_EQ_STR(lines[0].c_str(), "L1");
    TEST_EQ_STR(lines[4].c_str(), "L5...");

    // Invalid UTF-8 byte is replaced with U+FFFD cleanly
    lines = wrapAlertLines(std::string("X\xFFY"), 292, 5);
    TEST_EQ_U32(static_cast<uint32_t>(lines.size()), 1U);
    TEST_EQ_STR(lines[0].c_str(), "X\xEF\xBF\xBD" "Y");
}

static void test_build_header_badge(void) {
    AlertEvent ev;
    ev.is_etws = true;
    ev.category = "EARTHQUAKE";
    std::string h = buildHeaderBadge(ev);
    TEST_EQ_STR(h.c_str(), "!! EARTHQUAKE !!");

    ev.simulated = true;
    h = buildHeaderBadge(ev);
    TEST_EQ_STR(h.c_str(), "!! EARTHQUAKE !! [SIM]");

    // is_test takes precedence over simulated when both are true
    ev.is_test = true;
    h = buildHeaderBadge(ev);
    TEST_EQ_STR(h.c_str(), "!! EARTHQUAKE !! [TEST]");

    // Empty category falls back to "ETWS ALERT"
    ev.category.clear();
    ev.is_test = false;
    ev.simulated = false;
    h = buildHeaderBadge(ev);
    TEST_EQ_STR(h.c_str(), "!! ETWS ALERT !!");

    // Overlong category is truncated with ".." so total <= 24 chars
    ev.category = "VERY_LONG_DISASTER_CATEGORY_NAME";
    ev.simulated = true;
    h = buildHeaderBadge(ev);
    TEST_CHECK(h.size() <= 24U);
    TEST_CONTAINS(h.c_str(), ".. !! [SIM]");
}

static void test_core2_alert_state(void) {
    Core2AlertState st;
    TEST_CHECK(!st.isActive());
    TEST_CHECK(!st.isMuted());
    TEST_CHECK(st.tick(0) == Core2AlertState::TickAction::None);

    // Non-ETWS ping ignored
    AlertEvent ping;
    ping.is_etws = false;
    ping.event = "ping";
    TEST_CHECK(st.onEvent(ping, 100) == Core2AlertState::EventAction::Ignored);

    // 1. Primary arms alert & 30 s cutoff timer
    AlertEvent pri;
    pri.is_etws = true;
    pri.event = "primary";
    pri.category = "EARTHQUAKE";
    pri.msg_id = "0x1100";
    pri.serial = "0x4001";
    TEST_CHECK(st.onEvent(pri, 1000) == Core2AlertState::EventAction::NewAlert);
    TEST_CHECK(st.isActive());
    TEST_CHECK(!st.isMuted());
    TEST_EQ_I64(st.alertStartMs(), 1000);

    // Immediate beep at t=1000, quiet until +1200 ms, second beep at t=2200
    TEST_CHECK(st.tick(1000) == Core2AlertState::TickAction::Beep);
    TEST_CHECK(st.tick(2199) == Core2AlertState::TickAction::None);
    TEST_CHECK(st.tick(2200) == Core2AlertState::TickAction::Beep);

    // Duplicate primary ignored
    TEST_CHECK(st.onEvent(pri, 5000) == Core2AlertState::EventAction::Ignored);
    TEST_EQ_I64(st.alertStartMs(), 1000);

    // 2. Secondary updates text in-place WITHOUT resetting alert_start_ms_
    AlertEvent sec = pri;
    sec.event = "secondary";
    sec.text = "緊急地震速報 東京";
    TEST_CHECK(st.onEvent(sec, 6000) == Core2AlertState::EventAction::UpdateText);
    TEST_EQ_I64(st.alertStartMs(), 1000);
    TEST_EQ_STR(st.currentEvent().text.c_str(), "緊急地震速報 東京");

    // 3. 30 s speaker safety cutoff fires once at 1000 + 30000 = 31000 ms
    TEST_CHECK(st.tick(30999) == Core2AlertState::TickAction::Beep);
    TEST_CHECK(st.tick(31000) == Core2AlertState::TickAction::CutoffStopSpeaker);
    TEST_CHECK(st.isCutoffDone());
    TEST_CHECK(st.isActive()); // screen stays red until ack/mute
    TEST_CHECK(st.tick(35000) == Core2AlertState::TickAction::None);

    // 4. User mute clears active and marks muted; late secondary for SAME alert must NOT re-arm!
    st.onUserMute();
    TEST_CHECK(!st.isActive());
    TEST_CHECK(st.isMuted());
    TEST_CHECK(st.onEvent(sec, 36000) == Core2AlertState::EventAction::Ignored);
    TEST_CHECK(!st.isActive());

    // 5. New serial arms fresh alert
    AlertEvent pri2 = pri;
    pri2.serial = "0x4002";
    TEST_CHECK(st.onEvent(pri2, 40000) == Core2AlertState::EventAction::NewAlert);
    TEST_CHECK(st.isActive());
    TEST_CHECK(!st.isMuted());
    TEST_EQ_I64(st.alertStartMs(), 40000);

    // If muted before 30s, secondary still ignored
    st.onUserMute();
    AlertEvent sec2 = pri2;
    sec2.event = "secondary";
    sec2.text = "更新";
    TEST_CHECK(st.onEvent(sec2, 42000) == Core2AlertState::EventAction::Ignored);

    // 6. Ack event clears alert & mute state completely
    AlertEvent pri3 = pri;
    pri3.serial = "0x4003";
    TEST_CHECK(st.onEvent(pri3, 50000) == Core2AlertState::EventAction::NewAlert);
    AlertEvent ack;
    ack.is_etws = false;
    ack.event = "ack";
    TEST_CHECK(st.onEvent(ack, 51000) == Core2AlertState::EventAction::AckStandby);
    TEST_CHECK(!st.isActive());
    TEST_CHECK(!st.isMuted());
    TEST_CHECK(st.tick(52000) == Core2AlertState::TickAction::None);
}

int main() {
    test_utf8_seq_len();
    test_wrap_alert_lines();
    test_build_header_badge();
    test_core2_alert_state();
    std::puts("Core 2 ETWS monitor C++11 tests PASSED");
    return 0;
}
