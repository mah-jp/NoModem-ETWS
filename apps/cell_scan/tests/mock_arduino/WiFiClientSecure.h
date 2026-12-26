// SPDX-License-Identifier: AGPL-3.0-or-later
#ifndef MOCK_WIFI_CLIENT_SECURE_H_
#define MOCK_WIFI_CLIENT_SECURE_H_

#include "WiFiClient.h"

class WiFiClientSecure : public WiFiClient {
public:
    void setInsecure() {}
};

#endif
