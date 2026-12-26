/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Portable CLI argument parsers, URL validator, and help/usage formatters for cell_scan.
 * Pure C11 (zero ESP-IDF dependencies) so it builds and tests cleanly on both ESP32-S3 and host. */
#ifndef CELL_SCAN_CLI_H_
#define CELL_SCAN_CLI_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define CELL_SCAN_MHZ_MIN 1840.0f
#define CELL_SCAN_MHZ_MAX 2780.0f
#define CELL_SCAN_URL_MAX_LEN 191U

/* Parse MHz string in [1840.0, 2780.0] into 100 kHz-rounded kHz. */
bool cell_scan_parse_mhz_khz(const char *s, int32_t *out_khz);

/* Parse decimal integer string strictly within [lo, hi]. */
bool cell_scan_parse_int_range(const char *s, long lo, long hi, long *out);

/* Parse 64-bit decimal integer string strictly within [lo, hi]. */
bool cell_scan_parse_i64_range(const char *s, int64_t lo, int64_t hi, int64_t *out);

/* Parse HH:MM (24-hour clock, 00:00..23:59) into minutes since midnight (0..1439). */
bool cell_scan_parse_hhmm(const char *s, uint16_t *out_min);

/* Validate an HTTP/HTTPS URL (prefix, non-empty host, no whitespace/ctrl, <= 191 chars).
 * Writes a concrete reason to err_buf (when non-NULL) on failure. */
bool cell_scan_validate_http_url(const char *url, char *err_buf, size_t err_cap);

/* Return full multi-line CLI help text covering all shell commands and valid ranges. */
const char *cell_scan_cli_help_text(void);

/* Return specific usage string with valid ranges for a known command, or NULL if unknown. */
const char *cell_scan_cli_usage_for_cmd(const char *cmd);

#ifdef __cplusplus
}
#endif

#endif /* CELL_SCAN_CLI_H_ */
