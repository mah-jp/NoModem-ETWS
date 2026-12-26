/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Radio mode arbiter: strict time-multiplexing between esp_sdr LTE RX and esp_wifi STA. */
#ifndef ESP_PLATFORM
#ifndef _POSIX_C_SOURCE
#define _POSIX_C_SOURCE 200809L
#endif
#endif
#include "radio_arbiter.h"

#include <errno.h>
#include <string.h>

#ifdef ESP_PLATFORM
#include "sdkconfig.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <esp_sdr/esp_sdr.h>
#include "sdr_os.h"
#if defined(CONFIG_ETWS_STANDALONE_WIFI)
#include <time.h>
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_netif_sntp.h"
#include "esp_wifi.h"
#include "freertos/event_groups.h"
#include "etws_rx.h"
#endif
#else
#include <pthread.h>
#include <time.h>
#endif

#define LTE_IDLE_WAIT_MS 200U

#ifdef ESP_PLATFORM
static SDR_MUTEX_DEFINE(g_state_lock);
static SDR_MUTEX_DEFINE(g_op_lock);
#if defined(CONFIG_ETWS_STANDALONE_WIFI)
static const char *TAG = "radio_arbiter";
#endif

static inline void state_lock(void)   { sdr_mutex_lock(&g_state_lock); }
static inline void state_unlock(void) { sdr_mutex_unlock(&g_state_lock); }
static inline void op_lock(void)      { sdr_mutex_lock(&g_op_lock); }
static inline void op_unlock(void)    { sdr_mutex_unlock(&g_op_lock); }

static inline int64_t now_ms(void) { return esp_timer_get_time() / 1000; }
static inline void sleep_ms(uint32_t ms) { vTaskDelay(pdMS_TO_TICKS(ms)); }
#else
static pthread_mutex_t g_state_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_mutex_t g_op_lock = PTHREAD_MUTEX_INITIALIZER;

static inline void state_lock(void)   { (void)pthread_mutex_lock(&g_state_lock); }
static inline void state_unlock(void) { (void)pthread_mutex_unlock(&g_state_lock); }
static inline void op_lock(void)      { (void)pthread_mutex_lock(&g_op_lock); }
static inline void op_unlock(void)    { (void)pthread_mutex_unlock(&g_op_lock); }

static inline int64_t now_ms(void)
{
	struct timespec ts;
	if (timespec_get(&ts, TIME_UTC) != TIME_UTC) return 0;
	return (int64_t)ts.tv_sec * 1000 + (int64_t)(ts.tv_nsec / 1000000L);
}

static inline void sleep_ms(uint32_t ms)
{
	struct timespec req;
	req.tv_sec = (time_t)(ms / 1000U);
	req.tv_nsec = (long)((ms % 1000U) * 1000000UL);
	(void)nanosleep(&req, NULL);
}
#endif

static struct {
	bool initialized;
	radio_mode_t mode;
	bool lte_busy;
	radio_arbiter_hal_t hal;
	radio_arbiter_stats_t stats;
} g_arb;

static int default_wait_lte_idle(uint32_t timeout_ms, void *ctx)
{
	(void)ctx;
	int64_t deadline = now_ms() + (int64_t)timeout_ms;
	for (;;) {
		bool busy;
		state_lock();
		busy = g_arb.lte_busy;
		state_unlock();
		if (!busy) return 0;
		if (now_ms() >= deadline) return -ETIMEDOUT;
		sleep_ms(5);
	}
}

#if defined(ESP_PLATFORM) && defined(CONFIG_ETWS_STANDALONE_WIFI)

#define WIFI_CONNECTED_BIT BIT0
#define WIFI_FAIL_BIT      BIT1
#define WIFI_MAX_RETRY     2

static bool s_netif_ready;
static bool s_evt_loop_ready;
static esp_netif_t *s_sta_netif;
static EventGroupHandle_t s_wifi_events;
static esp_event_handler_instance_t s_inst_wifi;
static esp_event_handler_instance_t s_inst_ip;
static bool s_has_inst_wifi;
static bool s_has_inst_ip;
static bool s_wifi_inited;
static bool s_wifi_started;
static bool s_releasing;
static int s_retry_count;

static void esp_wifi_event_handler(void *arg, esp_event_base_t base, int32_t id, void *data)
{
	(void)arg;
	(void)data;
	if (!s_wifi_events) return;

	if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
		esp_wifi_connect();
	} else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
		if (!s_releasing && s_retry_count < WIFI_MAX_RETRY) {
			s_retry_count++;
			esp_wifi_connect();
		} else {
			xEventGroupSetBits(s_wifi_events, WIFI_FAIL_BIT);
		}
	} else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
		s_retry_count = 0;
		xEventGroupSetBits(s_wifi_events, WIFI_CONNECTED_BIT);
	}
}

static int esp_hal_sdr_suspend(void *ctx)
{
	(void)ctx;
	return esp_sdr_suspend();
}

static int esp_hal_sdr_resume(void *ctx)
{
	(void)ctx;
	return esp_sdr_resume_radio();
}

static void try_sntp_sync_once(void)
{
	if (etws_clock_is_valid()) return;

	esp_sntp_config_t sntp_cfg = ESP_NETIF_SNTP_DEFAULT_CONFIG("pool.ntp.org");
	if (esp_netif_sntp_init(&sntp_cfg) != ESP_OK) return;

	if (esp_netif_sntp_sync_wait(pdMS_TO_TICKS(1500)) == ESP_OK) {
		time_t t = 0;
		time(&t);
		if (t > 1700000000) {
			etws_clock_set_sntp((int64_t)t * 1000);
		}
	}
	esp_netif_sntp_deinit();
}

static int esp_hal_wifi_release(void *ctx)
{
	(void)ctx;
	s_releasing = true;

	if (s_wifi_started) {
		(void)esp_wifi_disconnect();
		(void)esp_wifi_stop();
		s_wifi_started = false;
	}
	if (s_has_inst_ip) {
		(void)esp_event_handler_instance_unregister(IP_EVENT, IP_EVENT_STA_GOT_IP, s_inst_ip);
		s_has_inst_ip = false;
	}
	if (s_has_inst_wifi) {
		(void)esp_event_handler_instance_unregister(WIFI_EVENT, ESP_EVENT_ANY_ID, s_inst_wifi);
		s_has_inst_wifi = false;
	}
	if (s_wifi_inited) {
		(void)esp_wifi_deinit();
		s_wifi_inited = false;
	}
	if (s_sta_netif) {
		esp_netif_destroy_default_wifi(s_sta_netif);
		s_sta_netif = NULL;
	}
	if (s_wifi_events) {
		vEventGroupDelete(s_wifi_events);
		s_wifi_events = NULL;
	}
	s_releasing = false;
	return 0;
}

static int esp_hal_wifi_connect(const char *ssid, const char *pass, uint32_t timeout_ms, void *ctx)
{
	(void)ctx;
	if (!ssid || ssid[0] == '\0') return -EINVAL;

	if (!s_netif_ready) {
		esp_err_t err = esp_netif_init();
		if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
			ESP_LOGE(TAG, "esp_netif_init failed: %d", (int)err);
			return -EIO;
		}
		s_netif_ready = true;
	}
	if (!s_evt_loop_ready) {
		esp_err_t err = esp_event_loop_create_default();
		if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
			ESP_LOGE(TAG, "esp_event_loop_create_default failed: %d", (int)err);
			return -EIO;
		}
		s_evt_loop_ready = true;
	}

	s_releasing = false;
	s_retry_count = 0;

	s_wifi_events = xEventGroupCreate();
	if (!s_wifi_events) return -ENOMEM;

	s_sta_netif = esp_netif_create_default_wifi_sta();
	if (!s_sta_netif) {
		(void)esp_hal_wifi_release(NULL);
		return -ENOMEM;
	}

	wifi_init_config_t init_cfg = WIFI_INIT_CONFIG_DEFAULT();
	esp_err_t err = esp_wifi_init(&init_cfg);
	if (err != ESP_OK) {
		ESP_LOGE(TAG, "esp_wifi_init failed: %d", (int)err);
		(void)esp_hal_wifi_release(NULL);
		return -EIO;
	}
	s_wifi_inited = true;

	err = esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID,
						  &esp_wifi_event_handler, NULL, &s_inst_wifi);
	if (err == ESP_OK) {
		s_has_inst_wifi = true;
		err = esp_event_handler_instance_register(IP_EVENT, IP_EVENT_STA_GOT_IP,
							  &esp_wifi_event_handler, NULL, &s_inst_ip);
	}
	if (err != ESP_OK) {
		(void)esp_hal_wifi_release(NULL);
		return -EIO;
	}
	s_has_inst_ip = true;

	wifi_config_t wifi_cfg;
	memset(&wifi_cfg, 0, sizeof(wifi_cfg));
	size_t ssid_len = strnlen(ssid, sizeof(wifi_cfg.sta.ssid));
	memcpy(wifi_cfg.sta.ssid, ssid, ssid_len);
	if (pass && pass[0] != '\0') {
		size_t pass_len = strnlen(pass, sizeof(wifi_cfg.sta.password));
		memcpy(wifi_cfg.sta.password, pass, pass_len);
		wifi_cfg.sta.threshold.authmode = WIFI_AUTH_WPA2_PSK;
	} else {
		wifi_cfg.sta.threshold.authmode = WIFI_AUTH_OPEN;
	}

	if (esp_wifi_set_mode(WIFI_MODE_STA) != ESP_OK ||
	    esp_wifi_set_config(WIFI_IF_STA, &wifi_cfg) != ESP_OK ||
	    esp_wifi_start() != ESP_OK) {
		(void)esp_hal_wifi_release(NULL);
		return -EIO;
	}
	s_wifi_started = true;

	uint32_t wait_ms = timeout_ms > 0 ? timeout_ms : 8000U;
	EventBits_t bits = xEventGroupWaitBits(s_wifi_events,
					       WIFI_CONNECTED_BIT | WIFI_FAIL_BIT,
					       pdFALSE, pdFALSE, pdMS_TO_TICKS(wait_ms));
	if ((bits & WIFI_CONNECTED_BIT) != 0) {
		try_sntp_sync_once();
		return 0;
	}
	(void)esp_hal_wifi_release(NULL);
	return (bits & WIFI_FAIL_BIT) ? -ECONNREFUSED : -ETIMEDOUT;
}

static radio_arbiter_hal_t default_hal(void)
{
	radio_arbiter_hal_t h = {
		.wait_lte_idle = default_wait_lte_idle,
		.sdr_suspend = esp_hal_sdr_suspend,
		.sdr_resume = esp_hal_sdr_resume,
		.wifi_connect = esp_hal_wifi_connect,
		.wifi_release = esp_hal_wifi_release,
		.ctx = NULL,
	};
	return h;
}

#elif defined(ESP_PLATFORM) /* 2-chip mode: no Wi-Fi/lwIP/TLS linked */

static int esp_hal_sdr_suspend(void *ctx)
{
	(void)ctx;
	return esp_sdr_suspend();
}

static int esp_hal_sdr_resume(void *ctx)
{
	(void)ctx;
	return esp_sdr_resume_radio();
}

static int esp_hal_wifi_disabled(const char *ssid, const char *pass, uint32_t timeout_ms, void *ctx)
{
	(void)ssid;
	(void)pass;
	(void)timeout_ms;
	(void)ctx;
	return -ENOTSUP;
}

static int esp_hal_wifi_release_noop(void *ctx)
{
	(void)ctx;
	return 0;
}

static radio_arbiter_hal_t default_hal(void)
{
	radio_arbiter_hal_t h = {
		.wait_lte_idle = default_wait_lte_idle,
		.sdr_suspend = esp_hal_sdr_suspend,
		.sdr_resume = esp_hal_sdr_resume,
		.wifi_connect = esp_hal_wifi_disabled,
		.wifi_release = esp_hal_wifi_release_noop,
		.ctx = NULL,
	};
	return h;
}

#else /* Host build */

static int host_hal_noop(void *ctx)
{
	(void)ctx;
	return 0;
}

static int host_hal_wifi_connect(const char *ssid, const char *pass, uint32_t timeout_ms, void *ctx)
{
	(void)ssid;
	(void)pass;
	(void)timeout_ms;
	(void)ctx;
	return 0;
}

static radio_arbiter_hal_t default_hal(void)
{
	radio_arbiter_hal_t h = {
		.wait_lte_idle = default_wait_lte_idle,
		.sdr_suspend = host_hal_noop,
		.sdr_resume = host_hal_noop,
		.wifi_connect = host_hal_wifi_connect,
		.wifi_release = host_hal_noop,
		.ctx = NULL,
	};
	return h;
}

#endif /* ESP_PLATFORM */

static void ensure_init(void)
{
	state_lock();
	if (!g_arb.initialized) {
		memset(&g_arb, 0, sizeof(g_arb));
		g_arb.initialized = true;
		g_arb.mode = RADIO_LTE_RX;
		g_arb.hal = default_hal();
	}
	state_unlock();
}

void radio_arbiter_init(const radio_arbiter_hal_t *hal)
{
	op_lock();
	state_lock();
	memset(&g_arb, 0, sizeof(g_arb));
	g_arb.initialized = true;
	g_arb.mode = RADIO_LTE_RX;
	if (hal) {
		g_arb.hal = *hal;
		if (!g_arb.hal.wait_lte_idle) g_arb.hal.wait_lte_idle = default_wait_lte_idle;
	} else {
		g_arb.hal = default_hal();
	}
	state_unlock();
	op_unlock();
}

void radio_arbiter_deinit(void)
{
	(void)radio_arbiter_release_wifi();
	state_lock();
	g_arb.initialized = false;
	g_arb.mode = RADIO_LTE_RX;
	g_arb.lte_busy = false;
	state_unlock();
}

radio_mode_t radio_arbiter_mode(void)
{
	ensure_init();
	state_lock();
	radio_mode_t m = g_arb.mode;
	state_unlock();
	return m;
}

bool radio_arbiter_is_lte_allowed(void)
{
	ensure_init();
	state_lock();
	bool ok = (g_arb.mode == RADIO_LTE_RX);
	state_unlock();
	return ok;
}

bool radio_arbiter_is_lte_allowed_cb(void *user)
{
	(void)user;
	return radio_arbiter_is_lte_allowed();
}

void radio_arbiter_lte_set_busy(bool busy)
{
	ensure_init();
	state_lock();
	g_arb.lte_busy = busy;
	state_unlock();
}

int radio_arbiter_acquire_wifi(const char *ssid, const char *pass, uint32_t timeout_ms)
{
	ensure_init();
	op_lock();

	state_lock();
	radio_arbiter_hal_t hal = g_arb.hal;
	if (g_arb.mode == RADIO_WIFI_ACTIVE) {
		state_unlock();
		op_unlock();
		return 0;
	}
	g_arb.mode = RADIO_WIFI_HANDOFF;
	g_arb.stats.wifi_acquire_attempts++;
	state_unlock();

	if (hal.wait_lte_idle) {
		(void)hal.wait_lte_idle(LTE_IDLE_WAIT_MS, hal.ctx);
	}

	int rc = 0;
	bool suspended = false;
	if (hal.sdr_suspend) {
		rc = hal.sdr_suspend(hal.ctx);
		if (rc != 0) {
			state_lock();
			g_arb.mode = RADIO_LTE_RX;
			g_arb.stats.wifi_acquire_fail++;
			state_unlock();
			op_unlock();
			return rc;
		}
		suspended = true;
		state_lock();
		g_arb.stats.sdr_suspends++;
		state_unlock();
	}

	if (hal.wifi_connect) {
		rc = hal.wifi_connect(ssid, pass, timeout_ms, hal.ctx);
	}

	if (rc != 0) {
		if (hal.wifi_release) {
			(void)hal.wifi_release(hal.ctx);
			state_lock();
			g_arb.stats.wifi_releases++;
			state_unlock();
		}
		if (suspended && hal.sdr_resume) {
			(void)hal.sdr_resume(hal.ctx);
			state_lock();
			g_arb.stats.sdr_resumes++;
			state_unlock();
		}
		state_lock();
		g_arb.mode = RADIO_LTE_RX;
		g_arb.stats.wifi_acquire_fail++;
		state_unlock();
		op_unlock();
		return rc;
	}

	state_lock();
	g_arb.mode = RADIO_WIFI_ACTIVE;
	g_arb.stats.wifi_acquire_ok++;
	state_unlock();

	op_unlock();
	return 0;
}

int radio_arbiter_release_wifi(void)
{
	ensure_init();
	op_lock();

	state_lock();
	radio_arbiter_hal_t hal = g_arb.hal;
	if (g_arb.mode == RADIO_LTE_RX) {
		state_unlock();
		op_unlock();
		return 0;
	}
	g_arb.mode = RADIO_WIFI_HANDOFF;
	state_unlock();

	if (hal.wifi_release) {
		(void)hal.wifi_release(hal.ctx);
		state_lock();
		g_arb.stats.wifi_releases++;
		state_unlock();
	}

	int resume_rc = 0;
	if (hal.sdr_resume) {
		resume_rc = hal.sdr_resume(hal.ctx);
		state_lock();
		g_arb.stats.sdr_resumes++;
		state_unlock();
	}

	state_lock();
	g_arb.mode = RADIO_LTE_RX;
	state_unlock();

	op_unlock();
	return resume_rc;
}

void radio_arbiter_get_stats(radio_arbiter_stats_t *out)
{
	if (!out) return;
	ensure_init();
	state_lock();
	*out = g_arb.stats;
	state_unlock();
}
