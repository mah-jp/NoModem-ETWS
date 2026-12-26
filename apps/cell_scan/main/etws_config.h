/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Bounded ETWS Wi-Fi, Web API, and dispatch rule configuration with NVS persistence and secret redaction. */
#ifndef ETWS_CONFIG_H_
#define ETWS_CONFIG_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define ETWS_CFG_SSID_MAX       33U
#define ETWS_CFG_PASS_MAX       65U
#define ETWS_CFG_URL_MAX        192U
#define ETWS_CFG_METHOD_MAX     8U
#define ETWS_CFG_BEARER_MAX     160U
#define ETWS_CFG_HDR_NAME_MAX   48U
#define ETWS_CFG_HDR_VAL_MAX    96U
#define ETWS_CFG_TPL_MAX        384U

#define ETWS_CFG_MAX_RETRIES_CAP 2U

typedef struct {
	bool     enabled;
	bool     allow_earthquake;
	bool     allow_tsunami;
	bool     allow_other;
	bool     allow_test;
	bool     allow_simulated;
	bool     time_window_enabled;
	bool     allow_when_time_unknown;
	uint16_t start_min;         /* 0..1439 (local time) */
	uint16_t end_min;           /* 0..1439 (local time; start > end = overnight) */
	int16_t  tz_offset_min;     /* e.g. 540 for JST (+09:00) */
	uint32_t cooldown_sec;      /* minimum seconds between dispatches (0 = none, default 30, max 86400) */
} etws_rule_config_t;

typedef struct {
	bool     api_enabled;
	char     wifi_ssid[ETWS_CFG_SSID_MAX];
	char     wifi_pass[ETWS_CFG_PASS_MAX];
	uint32_t wifi_timeout_ms;

	char     api_url[ETWS_CFG_URL_MAX];
	char     api_method[ETWS_CFG_METHOD_MAX];
	char     api_bearer[ETWS_CFG_BEARER_MAX];
	char     extra_hdr_name[ETWS_CFG_HDR_NAME_MAX];
	char     extra_hdr_val[ETWS_CFG_HDR_VAL_MAX];
	char     payload_tpl[ETWS_CFG_TPL_MAX];
	uint32_t timeout_ms;
	uint8_t  max_retries;       /* clamped to <= ETWS_CFG_MAX_RETRIES_CAP (2) */

	etws_rule_config_t rule;
} etws_config_t;

/* Populate cfg with compile-time defaults (Kconfig under ESP_PLATFORM, safe defaults on host). */
void etws_config_init_defaults(etws_config_t *cfg);

/* Clamp/sanitize fields (NUL-terminate strings, bound timeouts, retries <= 2, start/end < 1440, cooldown <= 86400). */
void etws_config_sanitize(etws_config_t *cfg);

/* Load from NVS namespace "etws" (or host simulated NVS); if not stored, leaves defaults intact and returns -ENOENT. */
int etws_config_load_nvs(etws_config_t *cfg);

/* Persist to NVS namespace "etws" (or host simulated NVS). Returns 0 on success or negative errno. */
int etws_config_save_nvs(const etws_config_t *cfg);

/* Erase stored configuration from NVS (or host simulated NVS). */
int etws_config_erase_nvs(void);

/* Persist/load buzzer volume (1..10) and style (0=chime, 1=beep) independently of cfg blob. */
int etws_buzzer_prefs_save(uint8_t vol, uint8_t style);
int etws_buzzer_prefs_load(uint8_t *vol_out, uint8_t *style_out);

/* Redact a bearer token: "(empty)" if empty, "****" + last 4 chars if len >= 8, else "****". */
void etws_config_redact_bearer(const char *secret, char *out, size_t cap);

/* Format a human-readable summary with api_bearer and wifi_pass redacted. Returns bytes written (excluding NUL). */
int etws_config_format_summary(const etws_config_t *cfg, char *out, size_t cap);

typedef enum {
	ETWS_LOCK_MODE_FIXED    = 0,
	ETWS_LOCK_MODE_AUTOSCAN = 1,
} etws_lock_mode_t;

#define ETWS_LOCK_KHZ_MIN 1840000
#define ETWS_LOCK_KHZ_MAX 2780000

typedef struct {
	etws_lock_mode_t mode;
	int32_t  fixed_khz;       /* 0 disables fixed lock; else 1840000..2780000 */
	int16_t  fixed_pci;       /* -1 = strongest on freq, 0..503 = specific PCI */
	bool     has_saved;       /* true after at least one autoscan selection saved */
	int32_t  saved_khz;       /* last autoscan-selected frequency (kHz) */
	int16_t  saved_pci;       /* PCI of saved cell (-1 if unknown) */
	uint8_t  saved_band;      /* LTE band number (e.g. 41, 1, 3) */
	float    saved_signal_db; /* relative PSS power (dB) */
	float    saved_snr_db;    /* PSS SNR (dB) */
	uint32_t scan_count;      /* number of completed autoscan updates */
} etws_lock_prefs_t;

/* Populate prefs with compile-time defaults (Kconfig under ESP_PLATFORM, AUTOSCAN + 2550.6 MHz on host). */
void etws_lock_prefs_init_defaults(etws_lock_prefs_t *prefs);

/* Clamp/sanitize lock preferences (mode, frequency bounds, PCI bounds, finite floats). */
void etws_lock_prefs_sanitize(etws_lock_prefs_t *prefs);

/* Load lock preferences from NVS "etws"/"lock_prefs" (or host simulated NVS). Returns -ENOENT if absent. */
int etws_lock_prefs_load(etws_lock_prefs_t *prefs);

/* Persist lock preferences to NVS "etws"/"lock_prefs" (or host simulated NVS). */
int etws_lock_prefs_save(const etws_lock_prefs_t *prefs);

/* Erase stored "lock_prefs" key only from NVS (or host simulated NVS). */
int etws_lock_prefs_reset(void);

/* Return human-readable mode string ("autoscan" or "fixed"). */
const char *etws_lock_mode_name(etws_lock_mode_t mode);

/* Format a concise lock preference summary. Returns bytes written (excluding NUL) or negative errno. */
int etws_lock_prefs_format_summary(const etws_lock_prefs_t *prefs, char *out, size_t cap);

#ifndef ESP_PLATFORM
/* Host test-only helpers to simulate corrupt NVS magic/version blobs (-EBADMSG). */
void etws_config_host_corrupt_nvs_for_test(uint32_t magic, uint16_t version);
void etws_lock_prefs_host_corrupt_for_test(uint32_t magic, uint16_t version);
#endif

#ifdef __cplusplus
}
#endif

#endif /* ETWS_CONFIG_H_ */
