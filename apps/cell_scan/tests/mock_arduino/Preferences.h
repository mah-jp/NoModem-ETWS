// SPDX-License-Identifier: AGPL-3.0-or-later
#ifndef MOCK_PREFERENCES_H_
#define MOCK_PREFERENCES_H_

#include "Arduino.h"

class Preferences {
public:
    bool begin(const char *, bool = false) { return true; }
    void end() {}
    String getString(const char *, const char *d = "") { return String(d); }
    bool getBool(const char *, bool d = false) { return d; }
    uint16_t getUShort(const char *, uint16_t d = 0) { return d; }
    int getInt(const char *, int d = 0) { return d; }
    uint32_t getUInt(const char *, uint32_t d = 0) { return d; }
    size_t putString(const char *, const char *) { return 0; }
    size_t putBool(const char *, bool) { return 0; }
    size_t putUShort(const char *, uint16_t) { return 0; }
    size_t putInt(const char *, int) { return 0; }
    size_t putUInt(const char *, uint32_t) { return 0; }
};

#endif
