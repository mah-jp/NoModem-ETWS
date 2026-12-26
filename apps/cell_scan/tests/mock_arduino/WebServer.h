// SPDX-License-Identifier: AGPL-3.0-or-later
#ifndef MOCK_WEBSERVER_H_
#define MOCK_WEBSERVER_H_

#include "Arduino.h"

#define HTTP_POST 3

class WebServer {
public:
    explicit WebServer(int) {}
    void on(const char *, int, void (*)()) {}
    void begin() {}
    void handleClient() {}
    String arg(const char *) { return String(""); }
    void send(int, const char *, const char *) {}
};

#endif
