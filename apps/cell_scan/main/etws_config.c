/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Modified by Masahiko Ohkubo (mah-jp) on 2026-12-25: added boot lock mode and autoscan target NVS persistence ("lock_prefs"). */
/* Bounded ETWS Wi-Fi, Web API, and dispatch rule configuration with NVS persistence and secret redaction. */
#include "etws_config.h"

#include <errno.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#ifdef ESP_PLATFORM
#include "sdkconfig.h"
#include "nvs.h"
#include "nvs_flash.h"
#endif

#define ETWS_NVS_NAMESPACE "etws"
#define ETWS_NVS_KEY       "cfg"
#define ETWS_NVS_BUZ_VOL   "buz_vol"
#define ETWS_NVS_BUZ_STY   "buz_sty"
#define ETWS_NVS_LOCK_KEY  "lock_prefs"
#define ETWS_NVS_MAGIC     0x45545753U /* "ETWS" */
#define ETWS_NVS_VERSION   1U
#define ETWS_LOCK_NVS_MAGIC   0x4C4F434BU /* "LOCK" */
#define ETWS_LOCK_NVS_VERSION 1U

typedef struct {
	uint32_t magic;
	uint32_t version;
	etws_config_t cfg;
} etws_nvs_blob_t;

typedef struct {
	uint32_t magic;
	uint32_t version;
	etws_lock_prefs_t prefs;
} etws_lock_nvs_blob_t;

#ifndef ESP_PLATFORM
static struct {
	bool valid;
	etws_nvs_blob_t blob;
	bool buz_valid;
	uint8_t buz_vol;
	uint8_t buz_sty;
	bool lock_valid;
	etws_lock_nvs_blob_t lock_blob;
} g_host_nvs;
#endif

static size_t bounded_strlen(const char *s, size_t max)
{
	size_t n = 0;
	while (n < max && s[n] != '\0') n++;
	return n;
}

static void copy_str(char *dst, size_t cap, const char *src)
{
	if (!dst || cap == 0) return;
	if (!src) {
		dst[0] = '\0';
		return;
	}
	size_t n = bounded_strlen(src, cap - 1U);
	memcpy(dst, src, n);
	dst[n] = '\0';
}

void etws_config_init_defaults(etws_config_t *cfg)
{
	if (!cfg) return;
	memset(cfg, 0, sizeof(*cfg));

#ifdef CONFIG_ETWS_API_ENABLE
	cfg->api_enabled = CONFIG_ETWS_API_ENABLE ? true : false;
#else
	cfg->api_enabled = false;
#endif

#ifdef CONFIG_ETWS_WIFI_SSID
	copy_str(cfg->wifi_ssid, sizeof(cfg->wifi_ssid), CONFIG_ETWS_WIFI_SSID);
#endif
#ifdef CONFIG_ETWS_WIFI_PASS
	copy_str(cfg->wifi_pass, sizeof(cfg->wifi_pass), CONFIG_ETWS_WIFI_PASS);
#endif
#ifdef CONFIG_ETWS_WIFI_CONNECT_TIMEOUT_MS
	cfg->wifi_timeout_ms = (uint32_t)CONFIG_ETWS_WIFI_CONNECT_TIMEOUT_MS;
#else
	cfg->wifi_timeout_ms = 8000U;
#endif

#ifdef CONFIG_ETWS_API_URL
	copy_str(cfg->api_url, sizeof(cfg->api_url), CONFIG_ETWS_API_URL);
#else
	copy_str(cfg->api_url, sizeof(cfg->api_url),
		 "http://homeassistant.local:8123/api/services/light/turn_on");
#endif
	copy_str(cfg->api_method, sizeof(cfg->api_method), "POST");
#ifdef CONFIG_ETWS_API_BEARER_TOKEN
	copy_str(cfg->api_bearer, sizeof(cfg->api_bearer), CONFIG_ETWS_API_BEARER_TOKEN);
#endif
#ifdef CONFIG_ETWS_API_PAYLOAD_TEMPLATE
	copy_str(cfg->payload_tpl, sizeof(cfg->payload_tpl), CONFIG_ETWS_API_PAYLOAD_TEMPLATE);
#else
	copy_str(cfg->payload_tpl, sizeof(cfg->payload_tpl), "{\"entity_id\":\"light.living_room\"}");
#endif
#ifdef CONFIG_ETWS_API_TIMEOUT_MS
	cfg->timeout_ms = (uint32_t)CONFIG_ETWS_API_TIMEOUT_MS;
#else
	cfg->timeout_ms = 5000U;
#endif
	cfg->max_retries = 1U;

	cfg->rule.enabled = true;
	cfg->rule.allow_earthquake = true;
	cfg->rule.allow_tsunami = true;
	cfg->rule.allow_other = true;
	cfg->rule.allow_test = false;
	cfg->rule.allow_simulated = true;
#ifdef CONFIG_ETWS_RULE_TIME_ENABLE
	cfg->rule.time_window_enabled = CONFIG_ETWS_RULE_TIME_ENABLE ? true : false;
#else
	cfg->rule.time_window_enabled = false;
#endif
	cfg->rule.allow_when_time_unknown = false;
#ifdef CONFIG_ETWS_RULE_START_MIN
	cfg->rule.start_min = (uint16_t)CONFIG_ETWS_RULE_START_MIN;
#else
	cfg->rule.start_min = 1080U; /* 18:00 */
#endif
#ifdef CONFIG_ETWS_RULE_END_MIN
	cfg->rule.end_min = (uint16_t)CONFIG_ETWS_RULE_END_MIN;
#else
	cfg->rule.end_min = 480U; /* 08:00 */
#endif
#ifdef CONFIG_ETWS_RULE_TZ_OFFSET_MIN
	cfg->rule.tz_offset_min = (int16_t)CONFIG_ETWS_RULE_TZ_OFFSET_MIN;
#else
	cfg->rule.tz_offset_min = 540; /* JST (+09:00) */
#endif
	cfg->rule.cooldown_sec = 30U;

	etws_config_sanitize(cfg);
}

void etws_config_sanitize(etws_config_t *cfg)
{
	if (!cfg) return;
	cfg->wifi_ssid[sizeof(cfg->wifi_ssid) - 1U] = '\0';
	cfg->wifi_pass[sizeof(cfg->wifi_pass) - 1U] = '\0';
	cfg->api_url[sizeof(cfg->api_url) - 1U] = '\0';
	cfg->api_method[sizeof(cfg->api_method) - 1U] = '\0';
	cfg->api_bearer[sizeof(cfg->api_bearer) - 1U] = '\0';
	cfg->extra_hdr_name[sizeof(cfg->extra_hdr_name) - 1U] = '\0';
	cfg->extra_hdr_val[sizeof(cfg->extra_hdr_val) - 1U] = '\0';
	cfg->payload_tpl[sizeof(cfg->payload_tpl) - 1U] = '\0';

	if (cfg->api_method[0] == '\0') {
		copy_str(cfg->api_method, sizeof(cfg->api_method), "POST");
	}
	if (cfg->wifi_timeout_ms < 500U) cfg->wifi_timeout_ms = 500U;
	if (cfg->wifi_timeout_ms > 60000U) cfg->wifi_timeout_ms = 60000U;
	if (cfg->timeout_ms < 200U) cfg->timeout_ms = 200U;
	if (cfg->timeout_ms > 30000U) cfg->timeout_ms = 30000U;
	if (cfg->max_retries > ETWS_CFG_MAX_RETRIES_CAP) {
		cfg->max_retries = (uint8_t)ETWS_CFG_MAX_RETRIES_CAP;
	}
	if (cfg->rule.start_min >= 1440U) cfg->rule.start_min %= 1440U;
	if (cfg->rule.end_min >= 1440U) cfg->rule.end_min %= 1440U;
	if (cfg->rule.tz_offset_min < -720) cfg->rule.tz_offset_min = -720;
	if (cfg->rule.tz_offset_min > 840) cfg->rule.tz_offset_min = 840;
	if (cfg->rule.cooldown_sec > 86400U) cfg->rule.cooldown_sec = 86400U;
}

#ifdef ESP_PLATFORM
static bool nvs_ready(bool may_erase)
{
	esp_err_t err = nvs_flash_init();
	if (may_erase && (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND)) {
		if (nvs_flash_erase() != ESP_OK) return false;
		err = nvs_flash_init();
	}
	return err == ESP_OK;
}
#endif

int etws_config_load_nvs(etws_config_t *cfg)
{
	if (!cfg) return -EINVAL;

#ifdef ESP_PLATFORM
	if (!nvs_ready(false)) return -EIO;
	nvs_handle_t h;
	esp_err_t err = nvs_open(ETWS_NVS_NAMESPACE, NVS_READONLY, &h);
	if (err == ESP_ERR_NVS_NOT_FOUND) return -ENOENT;
	if (err != ESP_OK) return -EIO;

	etws_nvs_blob_t blob;
	size_t sz = sizeof(blob);
	err = nvs_get_blob(h, ETWS_NVS_KEY, &blob, &sz);
	nvs_close(h);
	if (err == ESP_ERR_NVS_NOT_FOUND) return -ENOENT;
	if (err != ESP_OK || sz != sizeof(blob) ||
	    blob.magic != ETWS_NVS_MAGIC || blob.version != ETWS_NVS_VERSION) {
		return -EBADMSG;
	}
	*cfg = blob.cfg;
	etws_config_sanitize(cfg);
	return 0;
#else
	if (!g_host_nvs.valid) return -ENOENT;
	if (g_host_nvs.blob.magic != ETWS_NVS_MAGIC ||
	    g_host_nvs.blob.version != ETWS_NVS_VERSION) {
		return -EBADMSG;
	}
	*cfg = g_host_nvs.blob.cfg;
	etws_config_sanitize(cfg);
	return 0;
#endif
}

int etws_config_save_nvs(const etws_config_t *cfg)
{
	if (!cfg) return -EINVAL;

	etws_nvs_blob_t blob;
	memset(&blob, 0, sizeof(blob));
	blob.magic = ETWS_NVS_MAGIC;
	blob.version = ETWS_NVS_VERSION;
	blob.cfg = *cfg;
	etws_config_sanitize(&blob.cfg);

#ifdef ESP_PLATFORM
	if (!nvs_ready(true)) return -EIO;
	nvs_handle_t h;
	if (nvs_open(ETWS_NVS_NAMESPACE, NVS_READWRITE, &h) != ESP_OK) return -EIO;
	esp_err_t err = nvs_set_blob(h, ETWS_NVS_KEY, &blob, sizeof(blob));
	if (err == ESP_OK) err = nvs_commit(h);
	nvs_close(h);
	return err == ESP_OK ? 0 : -EIO;
#else
	g_host_nvs.blob = blob;
	g_host_nvs.valid = true;
	return 0;
#endif
}

int etws_config_erase_nvs(void)
{
#ifdef ESP_PLATFORM
	if (!nvs_ready(false)) return -EIO;
	nvs_handle_t h;
	esp_err_t err = nvs_open(ETWS_NVS_NAMESPACE, NVS_READWRITE, &h);
	if (err == ESP_ERR_NVS_NOT_FOUND) return 0;
	if (err != ESP_OK) return -EIO;
	err = nvs_erase_key(h, ETWS_NVS_KEY);
	if (err == ESP_ERR_NVS_NOT_FOUND) err = ESP_OK;
	(void)nvs_erase_key(h, ETWS_NVS_BUZ_VOL);
	(void)nvs_erase_key(h, ETWS_NVS_BUZ_STY);
	(void)nvs_erase_key(h, ETWS_NVS_LOCK_KEY);
	if (err == ESP_OK) err = nvs_commit(h);
	nvs_close(h);
	return err == ESP_OK ? 0 : -EIO;
#else
	memset(&g_host_nvs, 0, sizeof(g_host_nvs));
	return 0;
#endif
}

int etws_buzzer_prefs_save(uint8_t vol, uint8_t style)
{
	if (vol < 1U || vol > 10U || style > 1U) return -EINVAL;
#ifdef ESP_PLATFORM
	if (!nvs_ready(true)) return -EIO;
	nvs_handle_t h;
	if (nvs_open(ETWS_NVS_NAMESPACE, NVS_READWRITE, &h) != ESP_OK) return -EIO;
	esp_err_t err = nvs_set_u8(h, ETWS_NVS_BUZ_VOL, vol);
	if (err == ESP_OK) err = nvs_set_u8(h, ETWS_NVS_BUZ_STY, style);
	if (err == ESP_OK) err = nvs_commit(h);
	nvs_close(h);
	return err == ESP_OK ? 0 : -EIO;
#else
	g_host_nvs.buz_valid = true;
	g_host_nvs.buz_vol = vol;
	g_host_nvs.buz_sty = style;
	return 0;
#endif
}

int etws_buzzer_prefs_load(uint8_t *vol_out, uint8_t *style_out)
{
	if (!vol_out && !style_out) return -EINVAL;
#ifdef ESP_PLATFORM
	if (!nvs_ready(false)) return -EIO;
	nvs_handle_t h;
	esp_err_t err = nvs_open(ETWS_NVS_NAMESPACE, NVS_READONLY, &h);
	if (err == ESP_ERR_NVS_NOT_FOUND) return -ENOENT;
	if (err != ESP_OK) return -EIO;
	uint8_t v = 3U, s = 0U;
	esp_err_t ev = nvs_get_u8(h, ETWS_NVS_BUZ_VOL, &v);
	esp_err_t es = nvs_get_u8(h, ETWS_NVS_BUZ_STY, &s);
	nvs_close(h);
	if (ev != ESP_OK && es != ESP_OK) return -ENOENT;
	if (vol_out && ev == ESP_OK && v >= 1U && v <= 10U) *vol_out = v;
	if (style_out && es == ESP_OK && s <= 1U) *style_out = s;
	return 0;
#else
	if (!g_host_nvs.buz_valid) return -ENOENT;
	if (vol_out) *vol_out = g_host_nvs.buz_vol;
	if (style_out) *style_out = g_host_nvs.buz_sty;
	return 0;
#endif
}

void etws_config_redact_bearer(const char *secret, char *out, size_t cap)
{
	if (!out || cap == 0) return;
	if (!secret || secret[0] == '\0') {
		copy_str(out, cap, "(empty)");
		return;
	}
	size_t len = strlen(secret);
	if (len >= 8U) {
		(void)snprintf(out, cap, "****%s", secret + (len - 4U));
	} else {
		copy_str(out, cap, "****");
	}
}

int etws_config_format_summary(const etws_config_t *cfg, char *out, size_t cap)
{
	if (!cfg || !out || cap == 0) return -EINVAL;

	char bearer_masked[16];
	etws_config_redact_bearer(cfg->api_bearer, bearer_masked, sizeof(bearer_masked));
	const char *pass_masked = cfg->wifi_pass[0] ? "****" : "(empty)";

	unsigned sh = cfg->rule.start_min / 60U;
	unsigned sm = cfg->rule.start_min % 60U;
	unsigned eh = cfg->rule.end_min / 60U;
	unsigned em = cfg->rule.end_min % 60U;

	int n = snprintf(
		out, cap,
		"api=%s method=%s url=%s bearer=%s timeout_ms=%u retries=%u\n"
		"wifi_ssid=%s wifi_pass=%s wifi_timeout_ms=%u\n"
		"rule: en=%d eq=%d tsunami=%d other=%d test=%d sim=%d "
		"window=%s(%02u:%02u..%02u:%02u tz=%+dmin unk=%d) cooldown=%us",
		cfg->api_enabled ? "on" : "off",
		cfg->api_method[0] ? cfg->api_method : "POST",
		cfg->api_url[0] ? cfg->api_url : "(empty)",
		bearer_masked,
		(unsigned)cfg->timeout_ms,
		(unsigned)cfg->max_retries,
		cfg->wifi_ssid[0] ? cfg->wifi_ssid : "(empty)",
		pass_masked,
		(unsigned)cfg->wifi_timeout_ms,
		cfg->rule.enabled ? 1 : 0,
		cfg->rule.allow_earthquake ? 1 : 0,
		cfg->rule.allow_tsunami ? 1 : 0,
		cfg->rule.allow_other ? 1 : 0,
		cfg->rule.allow_test ? 1 : 0,
		cfg->rule.allow_simulated ? 1 : 0,
		cfg->rule.time_window_enabled ? "on" : "off",
		sh, sm, eh, em,
		(int)cfg->rule.tz_offset_min,
		cfg->rule.allow_when_time_unknown ? 1 : 0,
		(unsigned)cfg->rule.cooldown_sec);
	if (n < 0) return -EIO;
	return n;
}

void etws_lock_prefs_init_defaults(etws_lock_prefs_t *prefs)
{
	if (!prefs) return;
	memset(prefs, 0, sizeof(*prefs));

#if defined(CONFIG_ETWS_BOOT_MODE_FIXED) && CONFIG_ETWS_BOOT_MODE_FIXED
	prefs->mode = ETWS_LOCK_MODE_FIXED;
#else
	prefs->mode = ETWS_LOCK_MODE_AUTOSCAN;
#endif

#ifdef CONFIG_ETWS_AUTOLOCK_KHZ
	prefs->fixed_khz = (int32_t)CONFIG_ETWS_AUTOLOCK_KHZ;
#else
	prefs->fixed_khz = 2550600;
#endif
	prefs->fixed_pci = -1;
	prefs->has_saved = false;
	prefs->saved_khz = 0;
	prefs->saved_pci = -1;
	prefs->saved_band = 0;
	prefs->saved_signal_db = -99.0f;
	prefs->saved_snr_db = 0.0f;
	prefs->scan_count = 0U;

	etws_lock_prefs_sanitize(prefs);
}

void etws_lock_prefs_sanitize(etws_lock_prefs_t *prefs)
{
	if (!prefs) return;

	if (prefs->mode != ETWS_LOCK_MODE_FIXED && prefs->mode != ETWS_LOCK_MODE_AUTOSCAN) {
		prefs->mode = ETWS_LOCK_MODE_AUTOSCAN;
	}

	if (prefs->fixed_khz != 0 &&
	    (prefs->fixed_khz < ETWS_LOCK_KHZ_MIN || prefs->fixed_khz > ETWS_LOCK_KHZ_MAX)) {
		prefs->fixed_khz = 2550600;
	}

	if (prefs->fixed_khz == 0 || prefs->fixed_pci < -1 || prefs->fixed_pci > 503) {
		prefs->fixed_pci = -1;
	}

	if (!prefs->has_saved ||
	    prefs->saved_khz < ETWS_LOCK_KHZ_MIN || prefs->saved_khz > ETWS_LOCK_KHZ_MAX) {
		prefs->has_saved = false;
		prefs->saved_khz = 0;
		prefs->saved_pci = -1;
		prefs->saved_band = 0;
	} else if (prefs->saved_pci < -1 || prefs->saved_pci > 503) {
		prefs->saved_pci = -1;
	}

	if (!isfinite(prefs->saved_signal_db)) {
		prefs->saved_signal_db = -99.0f;
	}
	if (!isfinite(prefs->saved_snr_db)) {
		prefs->saved_snr_db = 0.0f;
	}
}

int etws_lock_prefs_load(etws_lock_prefs_t *prefs)
{
	if (!prefs) return -EINVAL;

#ifdef ESP_PLATFORM
	if (!nvs_ready(false)) return -EIO;
	nvs_handle_t h;
	esp_err_t err = nvs_open(ETWS_NVS_NAMESPACE, NVS_READONLY, &h);
	if (err == ESP_ERR_NVS_NOT_FOUND) return -ENOENT;
	if (err != ESP_OK) return -EIO;

	etws_lock_nvs_blob_t blob;
	size_t sz = sizeof(blob);
	err = nvs_get_blob(h, ETWS_NVS_LOCK_KEY, &blob, &sz);
	nvs_close(h);
	if (err == ESP_ERR_NVS_NOT_FOUND) return -ENOENT;
	if (err != ESP_OK || sz != sizeof(blob) ||
	    blob.magic != ETWS_LOCK_NVS_MAGIC || blob.version != ETWS_LOCK_NVS_VERSION) {
		return -EBADMSG;
	}
	*prefs = blob.prefs;
	etws_lock_prefs_sanitize(prefs);
	return 0;
#else
	if (!g_host_nvs.lock_valid) return -ENOENT;
	if (g_host_nvs.lock_blob.magic != ETWS_LOCK_NVS_MAGIC ||
	    g_host_nvs.lock_blob.version != ETWS_LOCK_NVS_VERSION) {
		return -EBADMSG;
	}
	*prefs = g_host_nvs.lock_blob.prefs;
	etws_lock_prefs_sanitize(prefs);
	return 0;
#endif
}

int etws_lock_prefs_save(const etws_lock_prefs_t *prefs)
{
	if (!prefs) return -EINVAL;

	etws_lock_nvs_blob_t blob;
	memset(&blob, 0, sizeof(blob));
	blob.magic = ETWS_LOCK_NVS_MAGIC;
	blob.version = ETWS_LOCK_NVS_VERSION;
	blob.prefs = *prefs;
	etws_lock_prefs_sanitize(&blob.prefs);

#ifdef ESP_PLATFORM
	if (!nvs_ready(true)) return -EIO;
	nvs_handle_t h;
	if (nvs_open(ETWS_NVS_NAMESPACE, NVS_READWRITE, &h) != ESP_OK) return -EIO;
	esp_err_t err = nvs_set_blob(h, ETWS_NVS_LOCK_KEY, &blob, sizeof(blob));
	if (err == ESP_OK) err = nvs_commit(h);
	nvs_close(h);
	return err == ESP_OK ? 0 : -EIO;
#else
	g_host_nvs.lock_blob = blob;
	g_host_nvs.lock_valid = true;
	return 0;
#endif
}

int etws_lock_prefs_reset(void)
{
#ifdef ESP_PLATFORM
	if (!nvs_ready(false)) return -EIO;
	nvs_handle_t h;
	esp_err_t err = nvs_open(ETWS_NVS_NAMESPACE, NVS_READWRITE, &h);
	if (err == ESP_ERR_NVS_NOT_FOUND) return 0;
	if (err != ESP_OK) return -EIO;
	err = nvs_erase_key(h, ETWS_NVS_LOCK_KEY);
	if (err == ESP_ERR_NVS_NOT_FOUND) err = ESP_OK;
	if (err == ESP_OK) err = nvs_commit(h);
	nvs_close(h);
	return err == ESP_OK ? 0 : -EIO;
#else
	g_host_nvs.lock_valid = false;
	memset(&g_host_nvs.lock_blob, 0, sizeof(g_host_nvs.lock_blob));
	return 0;
#endif
}

const char *etws_lock_mode_name(etws_lock_mode_t mode)
{
	return (mode == ETWS_LOCK_MODE_FIXED) ? "fixed" : "autoscan";
}

int etws_lock_prefs_format_summary(const etws_lock_prefs_t *prefs, char *out, size_t cap)
{
	if (!prefs || !out || cap == 0) return -EINVAL;

	char fixed_buf[40];
	if (prefs->fixed_khz == 0) {
		(void)snprintf(fixed_buf, sizeof(fixed_buf), "disabled");
	} else if (prefs->fixed_pci >= 0) {
		(void)snprintf(fixed_buf, sizeof(fixed_buf), "%.1fMHz(pci=%d)",
			       (double)prefs->fixed_khz / 1000.0, (int)prefs->fixed_pci);
	} else {
		(void)snprintf(fixed_buf, sizeof(fixed_buf), "%.1fMHz(pci=any)",
			       (double)prefs->fixed_khz / 1000.0);
	}

	char saved_buf[96];
	if (prefs->has_saved && prefs->saved_khz >= ETWS_LOCK_KHZ_MIN) {
		(void)snprintf(saved_buf, sizeof(saved_buf),
			       "%.1fMHz(B%u,pci=%d,sig=%.1fdB,snr=%.1fdB)",
			       (double)prefs->saved_khz / 1000.0,
			       (unsigned)prefs->saved_band,
			       (int)prefs->saved_pci,
			       (double)prefs->saved_signal_db,
			       (double)prefs->saved_snr_db);
	} else {
		(void)snprintf(saved_buf, sizeof(saved_buf), "(none)");
	}

	int n = snprintf(out, cap,
			 "mode=%s fixed=%s saved=%s scans=%u",
			 etws_lock_mode_name(prefs->mode),
			 fixed_buf,
			 saved_buf,
			 (unsigned)prefs->scan_count);
	if (n < 0) return -EIO;
	return n;
}

#ifndef ESP_PLATFORM
void etws_config_host_corrupt_nvs_for_test(uint32_t magic, uint16_t version)
{
	g_host_nvs.valid = true;
	g_host_nvs.blob.magic = magic;
	g_host_nvs.blob.version = (uint32_t)version;
}

void etws_lock_prefs_host_corrupt_for_test(uint32_t magic, uint16_t version)
{
	g_host_nvs.lock_valid = true;
	g_host_nvs.lock_blob.magic = magic;
	g_host_nvs.lock_blob.version = (uint32_t)version;
}
#endif
