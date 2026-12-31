/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Portable CLI argument parsers, URL validator, and help/usage formatters for cell_scan. */
#include "cell_scan_cli.h"

#include <ctype.h>
#include <errno.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

bool cell_scan_parse_mhz_khz(const char *s, int32_t *out_khz)
{
	if (!s || s[0] == '\0' || !out_khz) return false;
	if (!isdigit((unsigned char)s[0]) && s[0] != '.') return false;
	for (const char *p = s; *p; p++) {
		if (*p == 'x' || *p == 'X' || *p == 'p' || *p == 'P') return false;
	}
	errno = 0;
	char *end = NULL;
	float mhz = strtof(s, &end);
	if (errno != 0 || end == s || *end != '\0' || !isfinite(mhz)) return false;
	if (mhz < CELL_SCAN_MHZ_MIN || mhz > CELL_SCAN_MHZ_MAX) return false;
	*out_khz = (int32_t)lroundf(mhz * 10.0f) * 100;
	return true;
}

bool cell_scan_parse_int_range(const char *s, long lo, long hi, long *out)
{
	if (!s || s[0] == '\0' || !out) return false;
	if (isspace((unsigned char)s[0])) return false;
	errno = 0;
	char *end = NULL;
	long v = strtol(s, &end, 10);
	if (errno != 0 || end == s || *end != '\0' || v < lo || v > hi) return false;
	*out = v;
	return true;
}

bool cell_scan_parse_i64_range(const char *s, int64_t lo, int64_t hi, int64_t *out)
{
	if (!s || s[0] == '\0' || !out) return false;
	if (isspace((unsigned char)s[0])) return false;
	errno = 0;
	char *end = NULL;
	long long v = strtoll(s, &end, 10);
	if (errno != 0 || end == s || *end != '\0') return false;
	if ((int64_t)v < lo || (int64_t)v > hi) return false;
	*out = (int64_t)v;
	return true;
}

bool cell_scan_parse_hhmm(const char *s, uint16_t *out_min)
{
	if (!s || !out_min) return false;
	const char *colon = strchr(s, ':');
	if (!colon || colon == s || colon[1] == '\0') return false;
	if ((size_t)(colon - s) > 2U || strlen(colon + 1) > 2U) return false;
	for (const char *p = s; p < colon; p++) {
		if (!isdigit((unsigned char)*p)) return false;
	}
	for (const char *p = colon + 1; *p; p++) {
		if (!isdigit((unsigned char)*p)) return false;
	}
	char *end = NULL;
	long hh = strtol(s, &end, 10);
	if (end != colon || hh < 0 || hh > 23) return false;
	long mm = strtol(colon + 1, &end, 10);
	if (*end != '\0' || mm < 0 || mm > 59) return false;
	*out_min = (uint16_t)(hh * 60L + mm);
	return true;
}

static void write_err(char *err_buf, size_t err_cap, const char *msg)
{
	if (!err_buf || err_cap == 0U) return;
	(void)snprintf(err_buf, err_cap, "%s", msg ? msg : "invalid");
}

bool cell_scan_validate_http_url(const char *url, char *err_buf, size_t err_cap)
{
	if (!url || url[0] == '\0') {
		write_err(err_buf, err_cap, "URL is empty");
		return false;
	}
	size_t len = strlen(url);
	if (len > CELL_SCAN_URL_MAX_LEN) {
		write_err(err_buf, err_cap, "URL exceeds maximum length (191 chars)");
		return false;
	}
	const char *after_scheme = NULL;
	if (strncmp(url, "http://", 7) == 0) {
		after_scheme = url + 7;
	} else if (strncmp(url, "https://", 8) == 0) {
		after_scheme = url + 8;
	} else {
		write_err(err_buf, err_cap, "URL must start with http:// or https://");
		return false;
	}
	if (*after_scheme == '\0' || *after_scheme == '/' || *after_scheme == '?' ||
	    *after_scheme == '#' || *after_scheme == ':') {
		write_err(err_buf, err_cap, "URL missing host name");
		return false;
	}
	for (size_t i = 0; i < len; i++) {
		unsigned char c = (unsigned char)url[i];
		if (c <= 0x20U || c == 0x7FU) {
			write_err(err_buf, err_cap, "URL contains whitespace or control character");
			return false;
		}
	}
	if (err_buf && err_cap > 0U) err_buf[0] = '\0';
	return true;
}

const char *cell_scan_cli_help_text(void)
{
	return
		"Commands (XIAO ESP32S3 Plus receive-only LTE / ETWS):\n"
		"  help | ?                                Show this command summary\n"
		"  scan [band | from_MHz to_MHz]           Scan LTE cells (band 1..88, 1840.0..2780.0 MHz)\n"
		"  autoscan [lock]                         Scan JP LTE bands (B1/B3/B41) & save strongest; opt. lock\n"
		"  timescan <band | from_MHz to_MHz>       Scan for SIB16 UTC time anchor\n"
		"  time                                    Show current SIB16 UTC anchor\n"
		"  lock <MHz> [PCI]                        Monitor cell & ETWS (1840.0..2780.0 MHz, PCI 0..503)\n"
		"  xtal [set <ppb> | clear]                Show, store (-50000..50000 ppb), or clear crystal cal\n"
		"  oled <rot|test>                         Flip OLED 180 deg or render test pattern\n"
		"  etws status                             Show ETWS, clock, UART bridge, and lock prefs\n"
		"  etws lock <show|mode <autoscan|fixed>|freq <MHz|0> [PCI]|reset>\n"
		"                                          Configure boot lock mode (1840.0..2780.0 MHz, PCI 0..503)\n"
		"  etws sim <eq|tsunami|eqtsunami|jalert|test>  Inject simulated ETWS UPER alert\n"
		"  etws ack                                Acknowledge/mute alert and clear OLED\n"
		"  etws uart test                          Send UART ping & check ATOM Lite reply (GPIO44)\n"
		"  etws time <show|set <unix_sec>>         Show/set clock (1700000000..4102444800)\n"
		"  etws api <show|test|url <http(s)://...>|token <t>|enable <0|1>|window <on|off> [HH:MM HH:MM]>\n"
		"  etws wifi <ssid> [pass]                 Save standalone Wi-Fi credentials to NVS\n"
		"  buzzer [status|vol <1..10>|style <chime|beep>|play <preset>|test|mute]\n"
		"  diag <MHz>                              Single-point verbose RF diagnostics (1840.0..2780.0)\n"
		"  gain <0..80>                            Set RX gain (dB)\n"
		"  ppb <-200000..200000>                   Set crystal correction (ppb)\n"
		"  heap                                    Show free DRAM/PSRAM, stack, reset reason, uptime\n"
		"  selftest                                Run synthetic PSS/SSS on-chip self-test\n"
		"  softsim <load <len>|status|clear>       SoftSIM profile commands (2..512 even hex len)\n"
		"  version                                 Print firmware build stamp\n"
		"  reset                                   Restart ESP32-S3";
}

const char *cell_scan_cli_usage_for_cmd(const char *cmd)
{
	if (!cmd) return NULL;
	if (strcmp(cmd, "help") == 0 || strcmp(cmd, "?") == 0) {
		return "usage: help [command] (or '?')";
	}
	if (strcmp(cmd, "scan") == 0) {
		return "usage: scan [band <1..88> | <from_MHz> <to_MHz> (1840.0..2780.0)]";
	}
	if (strcmp(cmd, "autoscan") == 0) {
		return "usage: autoscan [lock]";
	}
	if (strcmp(cmd, "timescan") == 0) {
		return "usage: timescan <band <1..88> | <from_MHz> <to_MHz> (1840.0..2780.0)>";
	}
	if (strcmp(cmd, "time") == 0) {
		return "usage: time";
	}
	if (strcmp(cmd, "lock") == 0) {
		return "usage: lock <MHz (1840.0..2780.0)> [PCI (0..503)]";
	}
	if (strcmp(cmd, "xtal") == 0) {
		return "usage: xtal [set <-50000..50000> | clear]";
	}
	if (strcmp(cmd, "oled") == 0) {
		return "usage: oled <rot | test>";
	}
	if (strcmp(cmd, "etws") == 0) {
		return "usage: etws <status | lock <...> | sim <preset> | ack | uart test | time <show|set> | api <...> | wifi <ssid> [pass]>";
	}
	if (strcmp(cmd, "buzzer") == 0) {
		return "usage: buzzer [status | vol <1..10> | style <chime|beep> | play <preset> | test | mute]";
	}
	if (strcmp(cmd, "diag") == 0) {
		return "usage: diag <MHz (1840.0..2780.0)>";
	}
	if (strcmp(cmd, "gain") == 0) {
		return "usage: gain <0..80>";
	}
	if (strcmp(cmd, "ppb") == 0) {
		return "usage: ppb <-200000..200000>";
	}
	if (strcmp(cmd, "heap") == 0) {
		return "usage: heap";
	}
	if (strcmp(cmd, "selftest") == 0) {
		return "usage: selftest";
	}
	if (strcmp(cmd, "softsim") == 0) {
		return "usage: softsim <load <2..512 even> | status | clear>";
	}
	if (strcmp(cmd, "version") == 0) {
		return "usage: version";
	}
	if (strcmp(cmd, "reset") == 0) {
		return "usage: reset";
	}
	return NULL;
}
