/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Radio mode arbiter: strict time-multiplexing between esp_sdr LTE RX and esp_wifi STA. */
#ifndef RADIO_ARBITER_H_
#define RADIO_ARBITER_H_

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
	RADIO_LTE_RX = 0,
	RADIO_WIFI_HANDOFF,
	RADIO_WIFI_ACTIVE,
} radio_mode_t;

typedef struct {
	int (*wait_lte_idle)(uint32_t timeout_ms, void *ctx);
	int (*sdr_suspend)(void *ctx);
	int (*sdr_resume)(void *ctx);
	int (*wifi_connect)(const char *ssid, const char *pass, uint32_t timeout_ms, void *ctx);
	int (*wifi_release)(void *ctx);
	void *ctx;
} radio_arbiter_hal_t;

typedef struct {
	uint32_t wifi_acquire_attempts;
	uint32_t wifi_acquire_ok;
	uint32_t wifi_acquire_fail;
	uint32_t wifi_releases;
	uint32_t sdr_suspends;
	uint32_t sdr_resumes;
} radio_arbiter_stats_t;

/* Initialize arbiter. Passing NULL uses the default ESP-IDF HAL under ESP_PLATFORM
 * or a safe no-op HAL on host builds. */
void radio_arbiter_init(const radio_arbiter_hal_t *hal);
void radio_arbiter_deinit(void);

radio_mode_t radio_arbiter_mode(void);

/* Non-blocking check for Core 1 LTE RX loop: true only in RADIO_LTE_RX. */
bool radio_arbiter_is_lte_allowed(void);

/* Callback adapter matching etws_rx_callbacks_t::is_lte_allowed. */
bool radio_arbiter_is_lte_allowed_cb(void *user);

/* Optional Core 1 capture busy tracking so acquire_wifi waits for in-flight 1 ms captures. */
void radio_arbiter_lte_set_busy(bool busy);

/* Suspend LTE RX, connect Wi-Fi STA up to timeout_ms, and enter RADIO_WIFI_ACTIVE.
 * On any failure or timeout, always tears down Wi-Fi, calls sdr_resume, and returns to RADIO_LTE_RX. */
int radio_arbiter_acquire_wifi(const char *ssid, const char *pass, uint32_t timeout_ms);

/* Disconnect/stop/deinit Wi-Fi STA and resume esp_sdr LTE RX, returning to RADIO_LTE_RX. */
int radio_arbiter_release_wifi(void);

void radio_arbiter_get_stats(radio_arbiter_stats_t *out);

#ifdef __cplusplus
}
#endif

#endif /* RADIO_ARBITER_H_ */
