/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Pure C++11 core logic for M5Stack Core 2 ETWS monitor:
 * - Strict UTF-8 validation & width-aware line wrapping (dakuten non-splitting, <= 5 lines)
 * - Header badge formatting ([SIM] / [TEST]) bounded to 320 px screen width
 * - Active/muted (msg_id, serial) alert state machine with 30 s speaker safety cutoff
 * Zero Arduino / M5Unified dependencies so it is host-testable under -std=gnu++11 ASan/UBSan. */
#ifndef CORE2_MONITOR_CORE_H_
#define CORE2_MONITOR_CORE_H_

#include <cstdint>
#include <string>
#include <vector>

#include "../atom_lite_bridge/atom_bridge_core.h"

namespace core2_monitor {

static constexpr int     kScreenWidthPx   = 320;
static constexpr int     kMarginX         = 14;
static constexpr int     kBodyMaxWidthPx  = kScreenWidthPx - 2 * kMarginX; // 292 px
static constexpr size_t  kBodyMaxLines    = 5U;
static constexpr int64_t kMaxAlarmMs      = 30000;
static constexpr int64_t kBeepIntervalMs  = 1200;

inline bool isUtf8Cont(unsigned char b) {
    return (b & 0xC0U) == 0x80U;
}

inline size_t utf8SeqLen(const std::string &s, size_t pos, uint32_t &cp_out) {
    if (pos >= s.size()) {
        cp_out = 0xFFFDU;
        return 0U;
    }
    unsigned char b0 = static_cast<unsigned char>(s[pos]);
    if (b0 < 0x80U) {
        cp_out = b0;
        return 1U;
    }
    if (b0 >= 0xC2U && b0 <= 0xDFU) {
        if (pos + 1U < s.size()) {
            unsigned char b1 = static_cast<unsigned char>(s[pos + 1U]);
            if (isUtf8Cont(b1)) {
                cp_out = ((b0 & 0x1FU) << 6) | (b1 & 0x3FU);
                return 2U;
            }
        }
        cp_out = 0xFFFDU;
        return 1U;
    }
    if (b0 == 0xE0U) {
        if (pos + 2U < s.size()) {
            unsigned char b1 = static_cast<unsigned char>(s[pos + 1U]);
            unsigned char b2 = static_cast<unsigned char>(s[pos + 2U]);
            if (b1 >= 0xA0U && b1 <= 0xBFU && isUtf8Cont(b2)) {
                cp_out = ((b0 & 0x0FU) << 12) | ((b1 & 0x3FU) << 6) | (b2 & 0x3FU);
                return 3U;
            }
        }
        cp_out = 0xFFFDU;
        return 1U;
    }
    if ((b0 >= 0xE1U && b0 <= 0xECU) || b0 == 0xEEU || b0 == 0xEFU) {
        if (pos + 2U < s.size()) {
            unsigned char b1 = static_cast<unsigned char>(s[pos + 1U]);
            unsigned char b2 = static_cast<unsigned char>(s[pos + 2U]);
            if (isUtf8Cont(b1) && isUtf8Cont(b2)) {
                cp_out = ((b0 & 0x0FU) << 12) | ((b1 & 0x3FU) << 6) | (b2 & 0x3FU);
                return 3U;
            }
        }
        cp_out = 0xFFFDU;
        return 1U;
    }
    if (b0 == 0xEDU) {
        if (pos + 2U < s.size()) {
            unsigned char b1 = static_cast<unsigned char>(s[pos + 1U]);
            unsigned char b2 = static_cast<unsigned char>(s[pos + 2U]);
            // Reject UTF-16 surrogates U+D800..U+DFFF (b1 >= 0xA0)
            if (b1 >= 0x80U && b1 <= 0x9FU && isUtf8Cont(b2)) {
                cp_out = ((b0 & 0x0FU) << 12) | ((b1 & 0x3FU) << 6) | (b2 & 0x3FU);
                return 3U;
            }
        }
        cp_out = 0xFFFDU;
        return 1U;
    }
    if (b0 == 0xF0U) {
        if (pos + 3U < s.size()) {
            unsigned char b1 = static_cast<unsigned char>(s[pos + 1U]);
            unsigned char b2 = static_cast<unsigned char>(s[pos + 2U]);
            unsigned char b3 = static_cast<unsigned char>(s[pos + 3U]);
            if (b1 >= 0x90U && b1 <= 0xBFU && isUtf8Cont(b2) && isUtf8Cont(b3)) {
                cp_out = ((b0 & 0x07U) << 18) | ((b1 & 0x3FU) << 12) |
                         ((b2 & 0x3FU) << 6) | (b3 & 0x3FU);
                return 4U;
            }
        }
        cp_out = 0xFFFDU;
        return 1U;
    }
    if (b0 >= 0xF1U && b0 <= 0xF3U) {
        if (pos + 3U < s.size()) {
            unsigned char b1 = static_cast<unsigned char>(s[pos + 1U]);
            unsigned char b2 = static_cast<unsigned char>(s[pos + 2U]);
            unsigned char b3 = static_cast<unsigned char>(s[pos + 3U]);
            if (isUtf8Cont(b1) && isUtf8Cont(b2) && isUtf8Cont(b3)) {
                cp_out = ((b0 & 0x07U) << 18) | ((b1 & 0x3FU) << 12) |
                         ((b2 & 0x3FU) << 6) | (b3 & 0x3FU);
                return 4U;
            }
        }
        cp_out = 0xFFFDU;
        return 1U;
    }
    if (b0 == 0xF4U) {
        if (pos + 3U < s.size()) {
            unsigned char b1 = static_cast<unsigned char>(s[pos + 1U]);
            unsigned char b2 = static_cast<unsigned char>(s[pos + 2U]);
            unsigned char b3 = static_cast<unsigned char>(s[pos + 3U]);
            // <= U+10FFFF (b1 <= 0x8F)
            if (b1 >= 0x80U && b1 <= 0x8FU && isUtf8Cont(b2) && isUtf8Cont(b3)) {
                cp_out = ((b0 & 0x07U) << 18) | ((b1 & 0x3FU) << 12) |
                         ((b2 & 0x3FU) << 6) | (b3 & 0x3FU);
                return 4U;
            }
        }
        cp_out = 0xFFFDU;
        return 1U;
    }
    cp_out = 0xFFFDU;
    return 1U;
}

inline int glyphWidthPx16(uint32_t cp) {
    if (cp < 0x80U) return 8;
    if (cp >= 0xFF61U && cp <= 0xFF9FU) return 8; // half-width katakana + dakuten/handakuten
    return 16;
}

inline bool isCombiningMark(uint32_t cp) {
    return cp == 0xFF9EU || cp == 0xFF9FU;
}

inline bool hasNonWhitespaceAhead(const std::string &text, size_t pos) {
    while (pos < text.size()) {
        uint32_t cp = 0;
        size_t len = utf8SeqLen(text, pos, cp);
        if (len == 0U) break;
        if (cp != ' ' && cp != '\t' && cp != '\r' && cp != '\n') {
            return true;
        }
        pos += len;
    }
    return false;
}

inline int measureRemainingLinePx(const std::string &text, size_t pos, int limit_px) {
    int total = 0;
    int pending_ws_px = 0;
    while (pos < text.size()) {
        uint32_t cp = 0;
        size_t len = utf8SeqLen(text, pos, cp);
        if (len == 0U) break;
        if (cp == '\r') {
            pos += len;
            continue;
        }
        if (cp == '\n') {
            // Trailing whitespace before '\n' has no visible ink; check only non-ws ahead.
            return hasNonWhitespaceAhead(text, pos + len) ? (limit_px + 1) : total;
        }
        if (cp == ' ' || cp == '\t') {
            pending_ws_px += 8;
            pos += len;
            continue;
        }
        total += pending_ws_px + glyphWidthPx16(cp);
        pending_ws_px = 0;
        if (total > limit_px) return total;
        pos += len;
    }
    return total;
}

inline std::vector<std::string> wrapAlertLines(const std::string &text,
                                             int max_width_px = kBodyMaxWidthPx,
                                             size_t max_lines = kBodyMaxLines) {
    std::vector<std::string> lines;
    if (max_lines == 0U || max_width_px < 24) return lines;

    size_t pos = 0;
    while (pos < text.size() && lines.size() < max_lines) {
        std::string line;
        int line_w = 0;
        const bool is_last_line = (lines.size() + 1U == max_lines);
        const int ellipsis_w = 24; // "..." = 3 * 8 px
        bool truncated_here = false;

        while (pos < text.size()) {
            uint32_t cp = 0;
            size_t len = utf8SeqLen(text, pos, cp);
            if (len == 0U) break;
            if (cp == '\r') {
                pos += len;
                continue;
            }
            if (cp == '\n') {
                pos += len;
                if (is_last_line && hasNonWhitespaceAhead(text, pos)) {
                    truncated_here = true;
                }
                break;
            }

            // Keep base kana + combining dakuten/handakuten (0xFF9E/0xFF9F) together.
            size_t cluster_len = len;
            int cluster_w = glyphWidthPx16(cp);
            bool cluster_has_invalid = (cp == 0xFFFDU && static_cast<unsigned char>(text[pos]) >= 0x80U &&
                                        !(len == 3U &&
                                          static_cast<unsigned char>(text[pos]) == 0xEFU &&
                                          static_cast<unsigned char>(text[pos + 1U]) == 0xBFU &&
                                          static_cast<unsigned char>(text[pos + 2U]) == 0xBDU));
            if (pos + len < text.size()) {
                uint32_t next_cp = 0;
                size_t next_len = utf8SeqLen(text, pos + len, next_cp);
                if (next_len > 0U && isCombiningMark(next_cp)) {
                    cluster_len += next_len;
                    cluster_w += glyphWidthPx16(next_cp);
                }
            }

            if (is_last_line) {
                if ((cp == ' ' || cp == '\t') && !hasNonWhitespaceAhead(text, pos)) {
                    pos = text.size();
                    break;
                }
                int rem_w = measureRemainingLinePx(text, pos, max_width_px - line_w);
                if (line_w + rem_w <= max_width_px) {
                    // Everything visible remaining fits without ellipsis.
                    if (cp == '\t') {
                        line.push_back(' ');
                    } else if (cluster_has_invalid) {
                        line += "\xEF\xBF\xBD";
                    } else {
                        line.append(text, pos, cluster_len);
                    }
                    line_w += cluster_w;
                    pos += cluster_len;
                    continue;
                }
                if (line_w + cluster_w > (max_width_px - ellipsis_w) && !line.empty()) {
                    truncated_here = true;
                    break;
                }
            } else if (line_w + cluster_w > max_width_px && !line.empty()) {
                break;
            }

            if (cp == '\t') {
                line.push_back(' ');
            } else if (cluster_has_invalid) {
                line += "\xEF\xBF\xBD";
            } else {
                line.append(text, pos, cluster_len);
            }
            line_w += cluster_w;
            pos += cluster_len;
        }

        if (is_last_line && (truncated_here || hasNonWhitespaceAhead(text, pos))) {
            // Trim trailing spaces before ellipsis for clean visual edge.
            while (!line.empty() && line[line.size() - 1U] == ' ') {
                line.erase(line.size() - 1U);
            }
            line += "...";
        }
        lines.push_back(line);
    }
    return lines;
}

inline std::string buildHeaderBadge(const atom_bridge::AlertEvent &ev) {
    std::string cat = ev.category.empty() ? "ETWS ALERT" : ev.category;
    std::string badge;
    if (ev.is_test) {
        badge = " [TEST]";
    } else if (ev.simulated) {
        badge = " [SIM]";
    }
    const size_t max_total = 24U; // 24 * 12 px = 288 px <= 292 px
    const size_t fixed_len = 6U + badge.size(); // "!! " + " !!" + badge
    const size_t max_cat = (max_total > fixed_len) ? (max_total - fixed_len) : 2U;
    if (cat.size() > max_cat && max_cat >= 2U) {
        cat = cat.substr(0, max_cat - 2U) + "..";
    }
    return std::string("!! ") + cat + " !!" + badge;
}

class Core2AlertState {
public:
    enum class EventAction {
        Ignored = 0,
        NewAlert,
        UpdateText,
        AckStandby,
    };

    enum class TickAction {
        None = 0,
        Beep,
        CutoffStopSpeaker,
    };

    EventAction onEvent(const atom_bridge::AlertEvent &ev, int64_t now_ms) {
        if (!ev.is_etws) {
            if (ev.event == "ack") {
                active_            = false;
                muted_             = false;
                has_beeped_        = false;
                alarm_cutoff_done_ = false;
                msg_id_.clear();
                serial_.clear();
                return EventAction::AckStandby;
            }
            return EventAction::Ignored;
        }

        const bool has_id = !ev.msg_id.empty();
        const bool same_id = has_id && (ev.msg_id == msg_id_) && (ev.serial == serial_);

        // If the user already muted this exact alert, a late secondary must NOT re-arm it.
        if (muted_ && same_id && ev.event == "secondary") {
            return EventAction::Ignored;
        }

        // If this exact alert is already on screen:
        if (active_ && same_id) {
            if (ev.event == "secondary") {
                // Update body text in-place without resetting 30 s timer or re-arming cutoff.
                current_ev_ = ev;
                return EventAction::UpdateText;
            }
            return EventAction::Ignored;
        }

        // Brand new alert (or new primary after previous was acked/muted).
        active_            = true;
        muted_             = false;
        has_beeped_        = false;
        alarm_cutoff_done_ = false;
        alert_start_ms_    = now_ms;
        last_beep_ms_      = 0;
        msg_id_            = ev.msg_id;
        serial_            = ev.serial;
        current_ev_        = ev;
        return EventAction::NewAlert;
    }

    void onUserMute() {
        if (active_) {
            active_            = false;
            muted_             = true;
            has_beeped_        = false;
            alarm_cutoff_done_ = false;
        }
    }

    void reset() {
        active_            = false;
        muted_             = false;
        has_beeped_        = false;
        alarm_cutoff_done_ = false;
        alert_start_ms_    = 0;
        last_beep_ms_      = 0;
        msg_id_.clear();
        serial_.clear();
        current_ev_ = atom_bridge::AlertEvent();
    }

    TickAction tick(int64_t now_ms) {
        if (!active_ || alarm_cutoff_done_) {
            return TickAction::None;
        }
        if ((now_ms - alert_start_ms_) >= kMaxAlarmMs) {
            alarm_cutoff_done_ = true;
            return TickAction::CutoffStopSpeaker;
        }
        if (!has_beeped_ || (now_ms - last_beep_ms_) >= kBeepIntervalMs) {
            has_beeped_   = true;
            last_beep_ms_ = now_ms;
            return TickAction::Beep;
        }
        return TickAction::None;
    }

    bool isActive() const { return active_; }
    bool isMuted() const { return muted_; }
    bool isCutoffDone() const { return alarm_cutoff_done_; }
    int64_t alertStartMs() const { return alert_start_ms_; }
    const atom_bridge::AlertEvent &currentEvent() const { return current_ev_; }

private:
    bool                    active_            = false;
    bool                    muted_             = false;
    bool                    has_beeped_        = false;
    bool                    alarm_cutoff_done_ = false;
    int64_t                 alert_start_ms_    = 0;
    int64_t                 last_beep_ms_      = 0;
    std::string             msg_id_;
    std::string             serial_;
    atom_bridge::AlertEvent current_ev_;
};

} // namespace core2_monitor

#endif /* CORE2_MONITOR_CORE_H_ */
