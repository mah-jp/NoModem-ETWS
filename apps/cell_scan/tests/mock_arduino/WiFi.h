// SPDX-License-Identifier: AGPL-3.0-or-later
#ifndef MOCK_WIFI_H_
#define MOCK_WIFI_H_

#include "Arduino.h"

#define WL_CONNECTED 3
#define WIFI_STA 1

class IPAddress {
public:
    String toString() const { return String("127.0.0.1"); }
};

class WiFiClass {
public:
    int status() { return 0; }
    void mode(int) {}
    void begin(const char *, const char * = nullptr) {}
    void disconnect(bool = false) {}
    IPAddress localIP() { return IPAddress(); }
};

extern WiFiClass WiFi;

#endif
