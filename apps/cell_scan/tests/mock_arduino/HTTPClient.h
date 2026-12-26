// SPDX-License-Identifier: AGPL-3.0-or-later
#ifndef MOCK_HTTP_CLIENT_H_
#define MOCK_HTTP_CLIENT_H_

#include "WiFiClient.h"
#include "WiFiClientSecure.h"
#include <cstddef>
#include <cstdint>

class HTTPClient {
public:
    void setTimeout(uint32_t) {}
    bool begin(WiFiClient &, const char *) { return true; }
    bool begin(WiFiClientSecure &, const char *) { return true; }
    void addHeader(const char *, const char *) {}
    int POST(uint8_t *, size_t) { return 200; }
    void end() {}
};

#endif
