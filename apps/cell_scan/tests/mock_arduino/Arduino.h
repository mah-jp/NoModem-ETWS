// SPDX-License-Identifier: AGPL-3.0-or-later
#ifndef MOCK_ARDUINO_H_
#define MOCK_ARDUINO_H_

#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>

#define LOW  0
#define HIGH 1
#define INPUT 0
#define OUTPUT 1
#define INPUT_PULLUP 2
#define SERIAL_8N1 0x800001c

class String {
public:
    String() {}
    String(const char *s) : s_(s ? s : "") {}
    String(const std::string &s) : s_(s) {}
    const char *c_str() const { return s_.c_str(); }
    size_t length() const { return s_.size(); }
    bool isEmpty() const { return s_.empty(); }
    String &operator+=(char c) { s_.push_back(c); return *this; }
    String &operator=(const char *s) { s_ = s ? s : ""; return *this; }
    int indexOf(const char *n) const {
        size_t p = s_.find(n ? n : "");
        return p == std::string::npos ? -1 : static_cast<int>(p);
    }
private:
    std::string s_;
};

class HardwareSerial {
public:
    size_t setRxBufferSize(size_t n) { return n; }
    void begin(uint32_t, uint32_t = SERIAL_8N1, int = -1, int = -1) {}
    int available() { return 0; }
    int read() { return -1; }
    void println(const char * = "") {}
    void printf(const char *, ...) {}
};

extern HardwareSerial Serial;
extern HardwareSerial Serial1;
extern HardwareSerial Serial2;

inline uint32_t millis() { return 0U; }
inline void delay(uint32_t) {}
inline void pinMode(int, int) {}
inline void digitalWrite(int, int) {}
inline int digitalRead(int) { return HIGH; }
inline void neopixelWrite(int, uint8_t, uint8_t, uint8_t) {}
inline void rgbLedWrite(int, uint8_t, uint8_t, uint8_t) {}
inline void configTime(long, int, const char *, const char * = nullptr, const char * = nullptr) {}

#endif
