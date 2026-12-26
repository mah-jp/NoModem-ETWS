// SPDX-License-Identifier: AGPL-3.0-or-later
#ifndef MOCK_M5UNIFIED_H_
#define MOCK_M5UNIFIED_H_

#include "Arduino.h"

#define TFT_BLACK     0x0000
#define TFT_WHITE     0xFFFF
#define TFT_RED       0xF800
#define TFT_GREEN     0x07E0
#define TFT_LIGHTGREY 0xC618

namespace fonts {
struct FontDef {};
extern const FontDef efontJA_16;
extern const FontDef efontJA_24;
}

class MockSpeaker {
public:
    void setVolume(uint8_t) {}
    void stop() {}
    void tone(float, uint32_t) {}
};

class MockDisplay {
public:
    void fillScreen(int) {}
    void setTextColor(int, int = 0) {}
    void setTextWrap(bool) {}
    void setFont(const fonts::FontDef *) {}
    void setCursor(int, int) {}
    void println(const char *) {}
    void printf(const char *, ...) {}
};

class MockBtn {
public:
    bool wasPressed() { return false; }
};

class MockTouch {
public:
    int getCount() { return 0; }
};

class M5Class {
public:
    struct config_t {};
    config_t config() { return config_t(); }
    void begin(const config_t &) {}
    void update() {}
    MockSpeaker Speaker;
    MockDisplay Display;
    MockBtn BtnA, BtnB, BtnC;
    MockTouch Touch;
};

extern M5Class M5;

#endif
