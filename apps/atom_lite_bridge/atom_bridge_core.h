/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Pure C++11 core logic for ATOM Lite / Core 2 ETWS Wi-Fi / Home Assistant bridge:
 * - RFC 8259 top-level depth-aware JSON extraction (UTF-8/surrogate handling) & escaping
 * - Payload template renderer
 * - 64-bit wraparound-safe monotonic clock (49.7-day millis() rollover safe)
 * - Overnight JST time-of-day rule, late-secondary upgrade & cooldown checks
 * - 16-entry dedup ring & 1500 ms primary->secondary coalescer
 * - LED priority state tracker, concrete HTTP error reasons, and pure CLI command processor
 * Zero Arduino dependencies so it is unit-testable on Linux hosts under -std=gnu++11 ASan/UBSan. */
#ifndef ATOM_BRIDGE_CORE_H_
#define ATOM_BRIDGE_CORE_H_

#include <cctype>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <string>

namespace atom_bridge {

static constexpr size_t   kDedupCap      = 16;
static constexpr size_t   kPendingCap    = 8;
static constexpr uint32_t kGraceWindowMs = 1500U;
static constexpr size_t   kMaxHttpUrlLen = 191U;

struct AlertEvent {
    bool        is_etws    = false;
    std::string event;      // "primary", "secondary", "ack", "ping"
    std::string category;   // "EARTHQUAKE", "TSUNAMI", etc.
    std::string msg_id;     // "0x1100"
    std::string serial;     // "0x4001"
    bool        is_test         = false;
    bool        simulated       = false;
    bool        is_text_upgrade = false; // true when secondary arrives after primary already fired
    std::string text;                    // UTF-8 decoded body
    int64_t     rx_mono_ms      = 0;
};

struct LastSentInfo {
    bool        valid    = false;
    int64_t     mono_ms  = 0;
    std::string msg_id;
    std::string serial;
    bool        had_text = false;
};

enum class LedMode {
    AmberConnecting = 0,
    GreenReady,
    CyanPing,
    PurpleSkipped,
    RedAlert,
};

class MonotonicClock64 {
public:
    int64_t advance(uint32_t raw_ms) {
        if (!initialized_) {
            initialized_ = true;
            last_raw_    = raw_ms;
            accum_ms_    = static_cast<int64_t>(raw_ms);
            return accum_ms_;
        }
        uint32_t delta = raw_ms - last_raw_;
        last_raw_ = raw_ms;
        accum_ms_ += static_cast<int64_t>(delta);
        return accum_ms_;
    }

    int64_t now() const { return accum_ms_; }

private:
    bool     initialized_ = false;
    uint32_t last_raw_    = 0U;
    int64_t  accum_ms_    = 0;
};

inline bool isPolicySkipReason(const char *reason) {
    if (!reason) return false;
    return std::strcmp(reason, "OUT_OF_WINDOW") == 0 ||
           std::strcmp(reason, "TEST_BLOCKED") == 0 ||
           std::strcmp(reason, "TIME_UNKNOWN") == 0 ||
           std::strcmp(reason, "COOLDOWN") == 0;
}

class LedStateTracker {
public:
    void onPing(int64_t now_ms) {
        ping_until_ms_ = now_ms + 1200;
    }

    void onDispatchedAlert() {
        alert_active_  = true;
        skip_until_ms_ = 0;
    }

    void onSkippedAlert(int64_t now_ms) {
        skip_until_ms_ = now_ms + 5000;
    }

    void onRuleSkipped(const char *reason, int64_t now_ms, bool url2_dispatched = false) {
        if (reason && std::strcmp(reason, "ALREADY_SENT_PRIMARY") == 0) {
            onDispatchedAlert();
            return;
        }
        if (isPolicySkipReason(reason)) {
            onSkippedAlert(now_ms);
            return;
        }
        // DISABLED / NO_URL: do not flash Purple "daytime skip" LED.
        if (url2_dispatched) {
            onDispatchedAlert();
        }
    }

    void onAck() {
        alert_active_  = false;
        skip_until_ms_ = 0;
    }

    bool isAlertActive() const { return alert_active_; }

    LedMode evaluate(int64_t now_ms, bool wifi_connected, bool time_synced) const {
        if (now_ms < ping_until_ms_) return LedMode::CyanPing;
        if (now_ms < skip_until_ms_) return LedMode::PurpleSkipped;
        if (alert_active_) return LedMode::RedAlert;
        if (wifi_connected && time_synced) return LedMode::GreenReady;
        return LedMode::AmberConnecting;
    }

private:
    bool    alert_active_  = false;
    int64_t skip_until_ms_ = 0;
    int64_t ping_until_ms_ = 0;
};

class ButtonTracker {
public:
    static constexpr int64_t kDebounceMs      = 40;
    static constexpr int64_t kShortMaxMs      = 1000;
    static constexpr int64_t kLongMinMs       = 2000;
    static constexpr int64_t kPostLongGuardMs = 1500;

    enum class Event {
        None = 0,
        Short,
        Long,
    };

    void reset() {
        initialized_      = false;
        stable_pressed_   = false;
        raw_pressed_      = false;
        long_fired_       = false;
        suppress_release_ = false;
        raw_change_ms_    = 0;
        press_start_ms_   = 0;
        ignore_until_ms_  = 0;
    }

    bool isPressed() const { return stable_pressed_; }

    Event poll(bool level_low, int64_t now_ms) {
        if (!initialized_) {
            initialized_    = true;
            raw_pressed_    = level_low;
            stable_pressed_ = level_low;
            raw_change_ms_  = now_ms;
            if (level_low) press_start_ms_ = now_ms;
            return Event::None;
        }

        if (level_low != raw_pressed_) {
            raw_pressed_   = level_low;
            raw_change_ms_ = now_ms;
        }

        if ((now_ms - raw_change_ms_) >= kDebounceMs && stable_pressed_ != raw_pressed_) {
            stable_pressed_ = raw_pressed_;
            if (stable_pressed_) {
                press_start_ms_   = now_ms;
                long_fired_       = false;
                suppress_release_ = (ignore_until_ms_ > 0 && now_ms < ignore_until_ms_);
            } else {
                int64_t held_ms = now_ms - press_start_ms_;
                if (long_fired_) {
                    ignore_until_ms_  = now_ms + kPostLongGuardMs;
                    suppress_release_ = false;
                    return Event::None;
                }
                bool suppressed = suppress_release_ ||
                                  (ignore_until_ms_ > 0 && now_ms < ignore_until_ms_);
                suppress_release_ = false;
                if (!suppressed && held_ms >= 0 && held_ms < kShortMaxMs) {
                    return Event::Short;
                }
                return Event::None;
            }
        }

        if (stable_pressed_ && !long_fired_ && (now_ms - press_start_ms_) >= kLongMinMs) {
            long_fired_      = true;
            ignore_until_ms_ = now_ms + kPostLongGuardMs;
            return Event::Long;
        }

        return Event::None;
    }

private:
    bool    initialized_      = false;
    bool    stable_pressed_   = false;
    bool    raw_pressed_      = false;
    bool    long_fired_       = false;
    bool    suppress_release_ = false;
    int64_t raw_change_ms_    = 0;
    int64_t press_start_ms_   = 0;
    int64_t ignore_until_ms_  = 0;
};

class LineReader {
public:
    enum Status {
        NONE = 0,
        LINE_READY,
        OVERFLOW,
    };

    explicit LineReader(size_t max_len = 1024)
        : max_len_(max_len > 0 ? max_len : 1) {}

    Status feed(char ch, std::string &out_line) {
        if (ch == '\r' || ch == '\0') {
            return NONE;
        }
        if (drop_until_nl_) {
            if (ch == '\n') {
                drop_until_nl_ = false;
                buf_.clear();
                out_line.clear();
                return OVERFLOW;
            }
            return NONE;
        }
        if (ch == '\n') {
            if (buf_.empty()) {
                out_line.clear();
                return NONE;
            }
            out_line.swap(buf_);
            buf_.clear();
            return LINE_READY;
        }
        if (buf_.size() < max_len_) {
            buf_.push_back(ch);
            return NONE;
        }
        buf_.clear();
        drop_until_nl_ = true;
        return NONE;
    }

    bool isDropping() const { return drop_until_nl_; }
    size_t capacity() const { return max_len_; }
    size_t buffered() const { return buf_.size(); }

    void reset() {
        buf_.clear();
        drop_until_nl_ = false;
    }

private:
    size_t      max_len_;
    std::string buf_;
    bool        drop_until_nl_ = false;
};

class AckPulseTracker {
public:
    static constexpr int64_t kPulseMs     = 500;
    static constexpr int64_t kPongPulseMs = 120;

    void triggerDuration(int64_t now_ms, int64_t duration_ms) {
        int64_t target_end = now_ms + duration_ms;
        if (!active_ || target_end > end_ms_) {
            active_ = true;
            end_ms_ = target_end;
        }
    }

    void trigger(int64_t now_ms) {
        triggerDuration(now_ms, kPulseMs);
    }

    bool isLow(int64_t now_ms) {
        if (!active_) return false;
        if (now_ms >= end_ms_) {
            active_ = false;
            return false;
        }
        return true;
    }

    bool isActive() const { return active_; }

private:
    bool    active_ = false;
    int64_t end_ms_ = 0;
};

inline const char *httpErrorReason(int code) {
    switch (code) {
        case -101: return "Wi-Fi disconnected";
        case -102: return "invalid URL or HTTPClient begin failed";
        case -1:   return "connection refused";
        case -2:   return "send header failed";
        case -3:   return "send payload failed";
        case -4:   return "not connected";
        case -5:   return "connection lost";
        case -6:   return "no stream";
        case -7:   return "no HTTP server";
        case -8:   return "out of RAM";
        case -9:   return "encoding error";
        case -10:  return "stream write error";
        case -11:  return "read timeout";
        case 400:  return "bad request (check ha tpl JSON)";
        case 401:  return "unauthorized (check ha token)";
        case 403:  return "forbidden (token lacks permission)";
        case 404:  return "endpoint not found (check ha url)";
        case 405:  return "method not allowed (HTTP 405)";
        case 408:  return "request timeout (HTTP 408)";
        case 413:  return "payload too large (HTTP 413)";
        case 422:  return "unprocessable entity (check ha tpl JSON)";
        case 429:  return "rate limited (HTTP 429)";
        default:
            if (code >= 200 && code < 300) return "OK";
            if (code >= 500 && code < 600) return "Home Assistant server error";
            if (code >= 300 && code < 400) return "unexpected HTTP redirect";
            if (code >= 400 && code < 500) return "HTTP client error";
            return "unknown HTTP error";
    }
}

inline bool isHttpUrl(const std::string &url) {
    if (url.empty() || url.size() > kMaxHttpUrlLen) return false;
    size_t host_pos = 0;
    if (url.rfind("http://", 0) == 0) {
        host_pos = 7;
    } else if (url.rfind("https://", 0) == 0) {
        host_pos = 8;
    } else {
        return false;
    }
    if (host_pos >= url.size()) return false;
    char h0 = url[host_pos];
    if (h0 == '/' || h0 == '?' || h0 == '#' || h0 == ':') return false;
    for (size_t i = 0; i < url.size(); i++) {
        unsigned char c = static_cast<unsigned char>(url[i]);
        if (c <= 0x20U || c == 0x7FU) return false;
    }
    return true;
}

inline bool templateUsesText(const std::string &tpl) {
    return tpl.find("{{text}}") != std::string::npos;
}

struct BridgeConfig {
    bool        ha_enabled        = false;
    std::string ha_url            = "http://homeassistant.local:8123/api/services/light/turn_on";
    std::string ha_bearer         = "";
    std::string ha_tpl            = "{\"entity_id\":\"light.living_room\"}";
    std::string url2              = ""; // Optional secondary webhook (e.g. Core 2 http://<ip>/etws)
    bool        window_enabled    = true;
    uint16_t    start_min         = 18 * 60; // 18:00 (active 18:00..08:00, daytime skip 08:00..18:00)
    uint16_t    end_min           = 8 * 60;  // 08:00
    int         tz_offset_min     = 540;     // JST (+09:00)
    bool        allow_test        = true;
    bool        allow_when_no_time = false;
    uint32_t    cooldown_sec      = 30;
};

inline void sanitizeConfig(BridgeConfig &cfg) {
    if (cfg.start_min >= 1440U) cfg.start_min %= 1440U;
    if (cfg.end_min >= 1440U) cfg.end_min %= 1440U;
    if (cfg.tz_offset_min < -720) cfg.tz_offset_min = -720;
    if (cfg.tz_offset_min > 840) cfg.tz_offset_min = 840;
    if (cfg.cooldown_sec > 86400U) cfg.cooldown_sec = 86400U;
    if (!cfg.ha_url.empty() && !isHttpUrl(cfg.ha_url)) {
        cfg.ha_url.clear();
        cfg.ha_enabled = false;
    }
    if (!cfg.url2.empty() && !isHttpUrl(cfg.url2)) {
        cfg.url2.clear();
    }
    if (cfg.ha_tpl.empty() || cfg.ha_tpl[0] != '{' || cfg.ha_tpl[cfg.ha_tpl.size() - 1] != '}') {
        cfg.ha_tpl = "{\"entity_id\":\"light.living_room\"}";
    }
}

inline void appendUtf8(std::string &out, uint32_t cp) {
    if (cp <= 0x7FU) {
        out.push_back(static_cast<char>(cp));
    } else if (cp <= 0x7FFU) {
        out.push_back(static_cast<char>(0xC0U | (cp >> 6)));
        out.push_back(static_cast<char>(0x80U | (cp & 0x3FU)));
    } else if (cp <= 0xFFFFU) {
        out.push_back(static_cast<char>(0xE0U | (cp >> 12)));
        out.push_back(static_cast<char>(0x80U | ((cp >> 6) & 0x3FU)));
        out.push_back(static_cast<char>(0x80U | (cp & 0x3FU)));
    } else if (cp <= 0x10FFFFU) {
        out.push_back(static_cast<char>(0xF0U | (cp >> 18)));
        out.push_back(static_cast<char>(0x80U | ((cp >> 12) & 0x3FU)));
        out.push_back(static_cast<char>(0x80U | ((cp >> 6) & 0x3FU)));
        out.push_back(static_cast<char>(0x80U | (cp & 0x3FU)));
    } else {
        out += "\xEF\xBF\xBD";
    }
}

inline int hexVal(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

inline bool parseHex4(const std::string &s, size_t pos, uint32_t &val) {
    if (pos + 4 > s.size()) return false;
    uint32_t v = 0;
    for (int i = 0; i < 4; i++) {
        int h = hexVal(s[pos + i]);
        if (h < 0) return false;
        v = (v << 4) | static_cast<uint32_t>(h);
    }
    val = v;
    return true;
}

inline std::string jsonEscape(const std::string &in) {
    std::string out;
    out.reserve(in.size() + 16);
    for (size_t i = 0; i < in.size(); i++) {
        unsigned char c = static_cast<unsigned char>(in[i]);
        switch (c) {
            case '"':  out += "\\\""; break;
            case '\\': out += "\\\\"; break;
            case '\b': out += "\\b";  break;
            case '\f': out += "\\f";  break;
            case '\n': out += "\\n";  break;
            case '\r': out += "\\r";  break;
            case '\t': out += "\\t";  break;
            default:
                if (c < 0x20U) {
                    char buf[8];
                    std::snprintf(buf, sizeof(buf), "\\u%04x", static_cast<unsigned>(c));
                    out += buf;
                } else {
                    out.push_back(static_cast<char>(c));
                }
                break;
        }
    }
    return out;
}

inline size_t skipWs(const std::string &s, size_t i) {
    while (i < s.size() && (s[i] == ' ' || s[i] == '\t' || s[i] == '\r' || s[i] == '\n')) {
        i++;
    }
    return i;
}

inline bool findJsonKeyPos(const std::string &json, const char *key, size_t &val_pos) {
    std::string needle = std::string("\"") + key + "\"";
    size_t i = 0;
    bool in_str = false;
    int depth = 0;
    while (i < json.size()) {
        char c = json[i];
        if (!in_str) {
            if (c == '{' || c == '[') {
                depth++;
                i++;
                continue;
            }
            if (c == '}' || c == ']') {
                if (depth > 0) depth--;
                i++;
                continue;
            }
            if (c == '"') {
                if (depth == 1 && json.compare(i, needle.size(), needle) == 0) {
                    size_t after = skipWs(json, i + needle.size());
                    if (after < json.size() && json[after] == ':') {
                        val_pos = skipWs(json, after + 1);
                        return true;
                    }
                }
                in_str = true;
                i++;
                continue;
            }
        } else {
            if (c == '\\' && i + 1 < json.size()) {
                i += 2;
                continue;
            }
            if (c == '"') in_str = false;
        }
        i++;
    }
    return false;
}

inline bool jsonGetString(const std::string &json, const char *key, std::string &out) {
    size_t pos = 0;
    if (!findJsonKeyPos(json, key, pos)) return false;
    if (pos >= json.size() || json[pos] != '"') return false;
    pos++;
    std::string res;
    while (pos < json.size()) {
        char c = json[pos++];
        if (c == '"') {
            out = res;
            return true;
        }
        if (c == '\\') {
            if (pos >= json.size()) return false;
            char e = json[pos++];
            switch (e) {
                case '"':  res.push_back('"');  break;
                case '\\': res.push_back('\\'); break;
                case '/':  res.push_back('/');  break;
                case 'b':  res.push_back('\b'); break;
                case 'f':  res.push_back('\f'); break;
                case 'n':  res.push_back('\n'); break;
                case 'r':  res.push_back('\r'); break;
                case 't':  res.push_back('\t'); break;
                case 'u': {
                    uint32_t cp = 0;
                    if (!parseHex4(json, pos, cp)) return false;
                    pos += 4;
                    if (cp >= 0xD800U && cp <= 0xDBFFU) {
                        uint32_t low = 0;
                        if (pos + 2 <= json.size() && json[pos] == '\\' && json[pos + 1] == 'u' &&
                            parseHex4(json, pos + 2, low) && low >= 0xDC00U && low <= 0xDFFFU) {
                            pos += 6;
                            cp = 0x10000U + (((cp - 0xD800U) << 10) | (low - 0xDC00U));
                        } else {
                            cp = 0xFFFDU;
                        }
                    } else if (cp >= 0xDC00U && cp <= 0xDFFFU) {
                        cp = 0xFFFDU;
                    } else if (cp == 0U) {
                        // Never embed raw NUL into std::string (protects .c_str() consumers).
                        cp = 0xFFFDU;
                    }
                    appendUtf8(res, cp);
                    break;
                }
                default:
                    res.push_back(e);
                    break;
            }
        } else {
            res.push_back(c);
        }
    }
    return false;
}

inline bool isJsonDelimiter(char c) {
    return c == ',' || c == '}' || c == ']' || c == ' ' || c == '\t' || c == '\r' || c == '\n';
}

inline bool jsonGetBool(const std::string &json, const char *key, bool &out) {
    size_t pos = 0;
    if (!findJsonKeyPos(json, key, pos)) return false;
    if (json.compare(pos, 4, "true") == 0) {
        if (pos + 4 == json.size() || isJsonDelimiter(json[pos + 4])) {
            out = true;
            return true;
        }
        return false;
    }
    if (json.compare(pos, 5, "false") == 0) {
        if (pos + 5 == json.size() || isJsonDelimiter(json[pos + 5])) {
            out = false;
            return true;
        }
        return false;
    }
    return false;
}

inline bool parseUartLine(const std::string &line, int64_t now_mono_ms, AlertEvent &ev) {
    ev = AlertEvent();
    ev.rx_mono_ms = now_mono_ms;
    size_t start = line.find('{');
    if (start == std::string::npos) return false;
    std::string j = line.substr(start);
    bool is_etws = false;
    if (!jsonGetBool(j, "etws", is_etws)) return false;
    ev.is_etws = is_etws;
    (void)jsonGetString(j, "event", ev.event);
    if (!is_etws) {
        return !ev.event.empty();
    }
    if (!jsonGetString(j, "category", ev.category)) return false;
    (void)jsonGetString(j, "msg_id", ev.msg_id);
    (void)jsonGetString(j, "serial", ev.serial);
    (void)jsonGetBool(j, "test", ev.is_test);
    (void)jsonGetBool(j, "simulated", ev.simulated);
    (void)jsonGetString(j, "text", ev.text);
    if (ev.event.empty()) ev.event = ev.text.empty() ? "primary" : "secondary";
    return true;
}

inline std::string formatIsoTime(int64_t unix_sec, int tz_offset_min) {
    if (unix_sec < 1700000000LL) return "unknown";
    int64_t shifted = unix_sec + static_cast<int64_t>(tz_offset_min) * 60LL;
    time_t t = static_cast<time_t>(shifted);
    struct tm tm_buf;
#if defined(_WIN32)
    gmtime_s(&tm_buf, &t);
#else
    gmtime_r(&t, &tm_buf);
#endif
    int sign = tz_offset_min >= 0 ? '+' : '-';
    int abs_m = tz_offset_min >= 0 ? tz_offset_min : -tz_offset_min;
    if (abs_m > 840) abs_m = 840;
    char buf[96];
    std::snprintf(buf, sizeof(buf), "%04d-%02d-%02dT%02d:%02d:%02d%c%02d:%02d",
                  tm_buf.tm_year + 1900, tm_buf.tm_mon + 1, tm_buf.tm_mday,
                  tm_buf.tm_hour, tm_buf.tm_min, tm_buf.tm_sec,
                  sign, abs_m / 60, abs_m % 60);
    return std::string(buf);
}

inline std::string renderPayload(const std::string &tpl, const AlertEvent &ev,
                                 int64_t unix_sec, int tz_offset_min) {
    std::string esc_cat = jsonEscape(ev.category);
    std::string esc_id  = jsonEscape(ev.msg_id);
    std::string esc_sn  = jsonEscape(ev.serial);
    std::string esc_txt = jsonEscape(ev.text);
    std::string iso     = formatIsoTime(unix_sec, tz_offset_min);
    const char *is_test_str = ev.is_test ? "true" : "false";
    const char *sim_str     = ev.simulated ? "true" : "false";

    std::string out;
    out.reserve(tpl.size() + esc_txt.size() + 64);

    size_t i = 0;
    while (i < tpl.size()) {
        if (tpl[i] == '{' && i + 1 < tpl.size() && tpl[i + 1] == '{') {
            size_t end = tpl.find("}}", i + 2);
            if (end != std::string::npos) {
                size_t kstart = i + 2;
                size_t klen   = end - kstart;
                const std::string *str_val = nullptr;
                const char *cstr_val = nullptr;
                if ((klen == 8 && tpl.compare(kstart, 8, "category") == 0) ||
                    (klen == 4 && tpl.compare(kstart, 4, "type") == 0)) {
                    str_val = &esc_cat;
                } else if (klen == 6 && tpl.compare(kstart, 6, "msg_id") == 0) {
                    str_val = &esc_id;
                } else if (klen == 6 && tpl.compare(kstart, 6, "serial") == 0) {
                    str_val = &esc_sn;
                } else if (klen == 4 && tpl.compare(kstart, 4, "text") == 0) {
                    str_val = &esc_txt;
                } else if (klen == 8 && tpl.compare(kstart, 8, "time_iso") == 0) {
                    str_val = &iso;
                } else if (klen == 7 && tpl.compare(kstart, 7, "is_test") == 0) {
                    cstr_val = is_test_str;
                } else if (klen == 9 && tpl.compare(kstart, 9, "simulated") == 0) {
                    cstr_val = sim_str;
                }
                if (str_val != nullptr) {
                    out += *str_val;
                    i = end + 2;
                    continue;
                }
                if (cstr_val != nullptr) {
                    out += cstr_val;
                    i = end + 2;
                    continue;
                }
            }
        }
        out.push_back(tpl[i++]);
    }
    return out;
}

inline std::string buildFullAlertJson(const AlertEvent &ev, int64_t unix_sec, int tz_offset_min) {
    std::string iso = formatIsoTime(unix_sec, tz_offset_min);
    std::string out = "{\"etws\":true,\"event\":\"";
    out += jsonEscape(ev.event);
    out += "\",\"category\":\"";
    out += jsonEscape(ev.category);
    out += "\",\"msg_id\":\"";
    out += jsonEscape(ev.msg_id);
    out += "\",\"serial\":\"";
    out += jsonEscape(ev.serial);
    out += "\",\"test\":";
    out += (ev.is_test ? "true" : "false");
    out += ",\"simulated\":";
    out += (ev.simulated ? "true" : "false");
    out += ",\"time_iso\":\"";
    out += iso;
    out += "\",\"text\":\"";
    out += jsonEscape(ev.text);
    out += "\"}";
    return out;
}

inline std::string redactSecret(const std::string &secret) {
    if (secret.empty()) return "(empty)";
    if (secret.size() <= 4) return "****";
    return std::string("****") + secret.substr(secret.size() - 4);
}

inline bool parseHhMm(const std::string &s, uint16_t &out_min) {
    size_t colon = s.find(':');
    if (colon == std::string::npos || colon == 0 || colon > 2 ||
        colon + 1 >= s.size() || (s.size() - colon - 1) > 2) {
        return false;
    }
    for (size_t i = 0; i < s.size(); i++) {
        if (i == colon) continue;
        if (!std::isdigit(static_cast<unsigned char>(s[i]))) return false;
    }
    int hh = std::atoi(s.substr(0, colon).c_str());
    int mm = std::atoi(s.substr(colon + 1).c_str());
    if (hh < 0 || hh > 23 || mm < 0 || mm > 59) return false;
    out_min = static_cast<uint16_t>(hh * 60 + mm);
    return true;
}

inline bool parseUIntBounded(const std::string &s, uint32_t max_val, uint32_t &out_val) {
    if (s.empty()) return false;
    uint64_t acc = 0;
    for (size_t i = 0; i < s.size(); i++) {
        if (!std::isdigit(static_cast<unsigned char>(s[i]))) return false;
        acc = acc * 10ULL + static_cast<uint64_t>(s[i] - '0');
        if (acc > max_val) return false;
    }
    out_val = static_cast<uint32_t>(acc);
    return true;
}

inline const char *evaluateRules(const BridgeConfig &cfg, const AlertEvent &ev,
                                 int64_t unix_sec, int64_t now_mono_ms,
                                 const LastSentInfo &last_sent) {
    if (!cfg.ha_enabled) return "DISABLED";
    if (cfg.ha_url.empty()) return "NO_URL";
    if (ev.is_test && !cfg.allow_test) return "TEST_BLOCKED";

    const bool same_alert_upgrade =
        ev.is_text_upgrade && last_sent.valid &&
        last_sent.msg_id == ev.msg_id && last_sent.serial == ev.serial &&
        !last_sent.had_text;
    if (same_alert_upgrade && !templateUsesText(cfg.ha_tpl)) {
        return "ALREADY_SENT_PRIMARY";
    }

    if (cfg.window_enabled) {
        bool time_valid = (unix_sec >= 1700000000LL);
        if (!time_valid) {
            if (!cfg.allow_when_no_time) {
                return "TIME_UNKNOWN";
            }
        } else {
            int64_t local_sec = unix_sec + static_cast<int64_t>(cfg.tz_offset_min) * 60LL;
            int64_t mod_day = local_sec % 86400LL;
            if (mod_day < 0) mod_day += 86400LL;
            uint16_t minute = static_cast<uint16_t>(mod_day / 60LL);
            bool in_win;
            if (cfg.start_min == cfg.end_min) {
                in_win = true; // 24-hour window
            } else if (cfg.start_min < cfg.end_min) {
                in_win = (minute >= cfg.start_min && minute < cfg.end_min);
            } else {
                // Overnight wraparound (e.g. 18:00..08:00)
                in_win = (minute >= cfg.start_min || minute < cfg.end_min);
            }
            if (!in_win) return "OUT_OF_WINDOW";
        }
    }

    if (!same_alert_upgrade && last_sent.valid && cfg.cooldown_sec > 0) {
        int64_t elapsed_ms = now_mono_ms - last_sent.mono_ms;
        if (elapsed_ms >= 0 && elapsed_ms < static_cast<int64_t>(cfg.cooldown_sec) * 1000LL) {
            return "COOLDOWN";
        }
    }
    return "ALLOW";
}

inline const char *evaluateRules(const BridgeConfig &cfg, const AlertEvent &ev,
                                 int64_t unix_sec, int64_t now_mono_ms,
                                 bool has_last_sent, int64_t last_sent_mono_ms) {
    LastSentInfo info;
    info.valid   = has_last_sent;
    info.mono_ms = last_sent_mono_ms;
    return evaluateRules(cfg, ev, unix_sec, now_mono_ms, info);
}

struct CliResult {
    bool        ok             = true;
    bool        save_needed    = false;
    bool        wifi_reconnect = false;
    bool        trigger_test   = false;
    bool        trigger_sim    = false;
    bool        trigger_ack    = false;
    bool        print_status   = false;
    bool        print_help     = false;
    std::string message;
};

inline void splitFirstToken(const std::string &s, std::string &first, std::string &rest) {
    size_t sp = s.find(' ');
    if (sp == std::string::npos) {
        first = s;
        rest.clear();
        return;
    }
    first = s.substr(0, sp);
    size_t r = s.find_first_not_of(' ', sp);
    rest = (r == std::string::npos) ? "" : s.substr(r);
}

inline CliResult processCliCommand(const std::string &raw, BridgeConfig &cfg,
                                   std::string &wifi_ssid, std::string &wifi_pass) {
    CliResult res;
    size_t start = raw.find_first_not_of(" \t\r\n");
    if (start == std::string::npos) return res;
    size_t end = raw.find_last_not_of(" \t\r\n");
    std::string trimmed = raw.substr(start, end - start + 1);

    std::string cmd, rest;
    splitFirstToken(trimmed, cmd, rest);

    if (cmd == "help" || cmd == "?") { res.print_help = true; return res; }
    if (cmd == "status") { res.print_status = true; return res; }
    if (cmd == "ack")    { res.trigger_ack = true; res.message = "[CLI] alert cleared"; return res; }
    if (cmd == "test")   { res.trigger_test = true; return res; }
    if (cmd == "sim")    { res.trigger_sim = true; return res; }

    if (cmd == "wifi") {
        std::string ssid, pass;
        splitFirstToken(rest, ssid, pass);
        if (ssid.empty()) {
            res.ok = false;
            res.message = "usage: wifi <ssid> [<pass>] (SSID must not be empty)";
            return res;
        }
        wifi_ssid = ssid;
        wifi_pass = pass;
        res.save_needed = true;
        res.wifi_reconnect = true;
        res.message = std::string("[CLI] saved wifi ssid=") + ssid + " pass=" + redactSecret(pass);
        return res;
    }
    if (cmd == "ha") {
        std::string sub, val;
        splitFirstToken(rest, sub, val);
        if (sub == "url") {
            if (!isHttpUrl(val)) {
                res.ok = false;
                res.message = "error: ha url must be a valid http:// or https:// URL (non-empty host, <= 191 chars, no spaces/control chars)";
                return res;
            }
            cfg.ha_url = val;
            res.save_needed = true;
            res.message = std::string("[CLI] ha url=") + val;
            return res;
        }
        if (sub == "token") {
            cfg.ha_bearer = val;
            res.save_needed = true;
            res.message = std::string("[CLI] ha token=") + redactSecret(val);
            return res;
        }
        if (sub == "tpl") {
            size_t tstart = val.find_first_not_of(" \t");
            if (tstart == std::string::npos || val[tstart] != '{' || val[val.size() - 1] != '}') {
                res.ok = false;
                res.message = "error: ha tpl must be a non-empty JSON object starting with '{' and ending with '}'";
                return res;
            }
            cfg.ha_tpl = val.substr(tstart);
            res.save_needed = true;
            res.message = std::string("[CLI] ha tpl=") + cfg.ha_tpl;
            return res;
        }
        if (sub == "enable") {
            if (val != "0" && val != "1") {
                res.ok = false;
                res.message = "usage: ha enable <0|1> (valid values: 0 or 1)";
                return res;
            }
            cfg.ha_enabled = (val == "1");
            res.save_needed = true;
            res.message = cfg.ha_enabled ? "[CLI] ha enable=1" : "[CLI] ha enable=0";
            return res;
        }
        res.ok = false;
        res.message = "usage: ha <url|token|tpl|enable> <value>";
        return res;
    }
    if (cmd == "url2") {
        if (rest == "off" || rest.empty()) {
            cfg.url2.clear();
            res.save_needed = true;
            res.message = "[CLI] url2=(off)";
            return res;
        }
        if (!isHttpUrl(rest)) {
            res.ok = false;
            res.message = "error: url2 must be a valid http:// or https:// URL (non-empty host, <= 191 chars, no spaces/control chars, or 'off')";
            return res;
        }
        cfg.url2 = rest;
        res.save_needed = true;
        res.message = std::string("[CLI] url2=") + cfg.url2;
        return res;
    }
    if (cmd == "window") {
        std::string mode, times;
        splitFirstToken(rest, mode, times);
        if (mode == "off" || mode == "0") {
            cfg.window_enabled = false;
            res.save_needed = true;
            res.message = "[CLI] window=off";
            return res;
        }
        if (mode == "on" || mode == "1") {
            if (!times.empty()) {
                std::string s_st, s_ed;
                splitFirstToken(times, s_st, s_ed);
                uint16_t st = 0, ed = 0;
                if (!parseHhMm(s_st, st) || !parseHhMm(s_ed, ed)) {
                    res.ok = false;
                    res.message = "error: window times must be valid HH:MM HH:MM (00:00..23:59)";
                    return res;
                }
                cfg.start_min = st;
                cfg.end_min = ed;
            }
            cfg.window_enabled = true;
            res.save_needed = true;
            char buf[64];
            std::snprintf(buf, sizeof(buf), "[CLI] window=on %02u:%02u..%02u:%02u",
                          static_cast<unsigned>(cfg.start_min / 60),
                          static_cast<unsigned>(cfg.start_min % 60),
                          static_cast<unsigned>(cfg.end_min / 60),
                          static_cast<unsigned>(cfg.end_min % 60));
            res.message = buf;
            return res;
        }
        res.ok = false;
        res.message = "usage: window <on|off> [<HH:MM> <HH:MM>] (valid range: 00:00..23:59)";
        return res;
    }
    if (cmd == "allow_test") {
        if (rest != "0" && rest != "1") {
            res.ok = false;
            res.message = "usage: allow_test <0|1> (valid values: 0 or 1)";
            return res;
        }
        cfg.allow_test = (rest == "1");
        res.save_needed = true;
        res.message = cfg.allow_test ? "[CLI] allow_test=1" : "[CLI] allow_test=0";
        return res;
    }
    if (cmd == "allow_no_time") {
        if (rest != "0" && rest != "1") {
            res.ok = false;
            res.message = "usage: allow_no_time <0|1> (valid values: 0 or 1)";
            return res;
        }
        cfg.allow_when_no_time = (rest == "1");
        res.save_needed = true;
        res.message = cfg.allow_when_no_time ? "[CLI] allow_no_time=1" : "[CLI] allow_no_time=0";
        return res;
    }
    if (cmd == "cooldown") {
        uint32_t sec = 0;
        if (!parseUIntBounded(rest, 86400U, sec)) {
            res.ok = false;
            res.message = "error: cooldown must be an integer in 0..86400 seconds";
            return res;
        }
        cfg.cooldown_sec = sec;
        res.save_needed = true;
        char buf[48];
        std::snprintf(buf, sizeof(buf), "[CLI] cooldown=%lu s", static_cast<unsigned long>(sec));
        res.message = buf;
        return res;
    }

    res.ok = false;
    res.message = std::string("unknown command: ") + cmd + " (type 'help')";
    return res;
}

class AlertCoalescer {
public:
    void feedPrimaryOrSecondary(const AlertEvent &ev, int64_t now_mono_ms) {
        if (ev.event == "secondary") {
            // If matching pending primary exists in queue, upgrade & fire immediately.
            for (size_t i = 0; i < kPendingCap; i++) {
                if (pending_[i].used &&
                    pending_[i].ev.msg_id == ev.msg_id &&
                    pending_[i].ev.serial == ev.serial) {
                    pending_[i].ev = ev;
                    pending_[i].ev.is_text_upgrade = false;
                    pending_[i].ev.rx_mono_ms = now_mono_ms;
                    pending_[i].fire_at_ms = now_mono_ms;
                    recordDedup(ev.msg_id, ev.serial, true);
                    return;
                }
            }
            if (isDup(ev.msg_id, ev.serial, true)) return;
            const bool had_primary_only = hasPrimaryWithoutText(ev.msg_id, ev.serial);
            recordDedup(ev.msg_id, ev.serial, true);
            size_t slot = allocPendingSlot();
            pending_[slot].used = true;
            pending_[slot].ev = ev;
            pending_[slot].ev.is_text_upgrade = had_primary_only;
            pending_[slot].ev.rx_mono_ms = now_mono_ms;
            pending_[slot].fire_at_ms = now_mono_ms;
            return;
        }
        // primary event
        if (isDup(ev.msg_id, ev.serial, false)) return;
        recordDedup(ev.msg_id, ev.serial, false);
        size_t slot = allocPendingSlot();
        pending_[slot].used = true;
        pending_[slot].ev = ev;
        pending_[slot].ev.is_text_upgrade = false;
        pending_[slot].ev.rx_mono_ms = now_mono_ms;
        if (!ev.text.empty()) {
            pending_[slot].fire_at_ms = now_mono_ms;
        } else {
            // Wait up to kGraceWindowMs for matching secondary text before firing.
            pending_[slot].fire_at_ms = now_mono_ms + kGraceWindowMs;
        }
    }

    bool pollReady(int64_t now_mono_ms, AlertEvent &out) {
        size_t best = kPendingCap;
        for (size_t i = 0; i < kPendingCap; i++) {
            if (!pending_[i].used || now_mono_ms < pending_[i].fire_at_ms) continue;
            if (best == kPendingCap ||
                pending_[i].fire_at_ms < pending_[best].fire_at_ms ||
                (pending_[i].fire_at_ms == pending_[best].fire_at_ms &&
                 pending_[i].ev.rx_mono_ms < pending_[best].ev.rx_mono_ms)) {
                best = i;
            }
        }
        if (best == kPendingCap) return false;
        out = pending_[best].ev;
        pending_[best].used = false;
        return true;
    }

    void clearPending() {
        for (size_t i = 0; i < kPendingCap; i++) {
            pending_[i].used = false;
        }
    }

    size_t pendingCount() const {
        size_t cnt = 0;
        for (size_t i = 0; i < kPendingCap; i++) {
            if (pending_[i].used) cnt++;
        }
        return cnt;
    }

private:
    struct DedupEntry {
        std::string msg_id;
        std::string serial;
        bool        has_text = false;
        bool        used     = false;
    };

    struct PendingSlot {
        bool       used       = false;
        AlertEvent ev;
        int64_t    fire_at_ms = 0;
    };

    size_t allocPendingSlot() const {
        for (size_t i = 0; i < kPendingCap; i++) {
            if (!pending_[i].used) return i;
        }
        // Queue full: evict earliest-firing slot so newest alerts aren't lost.
        size_t oldest = 0;
        for (size_t i = 1; i < kPendingCap; i++) {
            if (pending_[i].fire_at_ms < pending_[oldest].fire_at_ms) {
                oldest = i;
            }
        }
        return oldest;
    }

    bool hasPrimaryWithoutText(const std::string &id, const std::string &sn) const {
        for (size_t i = 0; i < kDedupCap; i++) {
            if (ring_[i].used && ring_[i].msg_id == id && ring_[i].serial == sn && !ring_[i].has_text) {
                return true;
            }
        }
        return false;
    }

    bool isDup(const std::string &id, const std::string &sn, bool has_text) const {
        for (size_t i = 0; i < kDedupCap; i++) {
            if (!ring_[i].used) continue;
            if (ring_[i].msg_id == id && ring_[i].serial == sn) {
                if (ring_[i].has_text || !has_text) return true;
            }
        }
        return false;
    }

    void recordDedup(const std::string &id, const std::string &sn, bool has_text) {
        for (size_t i = 0; i < kDedupCap; i++) {
            if (ring_[i].used && ring_[i].msg_id == id && ring_[i].serial == sn) {
                if (has_text) ring_[i].has_text = true;
                return;
            }
        }
        ring_[head_].msg_id   = id;
        ring_[head_].serial   = sn;
        ring_[head_].has_text = has_text;
        ring_[head_].used     = true;
        head_ = (head_ + 1) % kDedupCap;
    }

    DedupEntry  ring_[kDedupCap];
    size_t      head_ = 0;
    PendingSlot pending_[kPendingCap];
};

} // namespace atom_bridge

#endif /* ATOM_BRIDGE_CORE_H_ */
