/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Home Assistant / configurable Web API request builder, RFC 8259 JSON escaping, and transport interface. */
#ifndef ETWS_API_H_
#define ETWS_API_H_

#include <stddef.h>
#include <stdint.h>

#include "etws_config.h"
#include "etws_decode.h"

#ifdef __cplusplus
extern "C" {
#endif

#define ETWS_HTTP_MAX_HEADERS  4U
#define ETWS_HTTP_HDR_NAME_MAX 48U
#define ETWS_HTTP_HDR_VAL_MAX  192U
#define ETWS_HTTP_BODY_MAX     1024U
#define ETWS_HTTP_RESP_MAX     256U

typedef struct {
	char name[ETWS_HTTP_HDR_NAME_MAX];
	char value[ETWS_HTTP_HDR_VAL_MAX];
} etws_http_header_t;

typedef struct {
	char url[ETWS_CFG_URL_MAX];
	char method[ETWS_CFG_METHOD_MAX];
	etws_http_header_t headers[ETWS_HTTP_MAX_HEADERS];
	size_t num_headers;
	char body[ETWS_HTTP_BODY_MAX];
	size_t body_len;
	uint32_t timeout_ms;
} etws_http_req_t;

typedef struct {
	int status_code;
	int err;
	char body[ETWS_HTTP_RESP_MAX];
	size_t body_len;
} etws_http_resp_t;

typedef struct {
	int (*send)(const etws_http_req_t *req, etws_http_resp_t *resp, void *ctx);
	void *ctx;
} etws_http_transport_t;

/* RFC 8259 JSON string content escaping (without surrounding quotes).
 * Escapes ", \, control chars < 0x20, preserves valid UTF-8, replaces invalid UTF-8 bytes with \ufffd.
 * Returns bytes written (excluding NUL), or negative errno (-EINVAL / -ENOSPC). */
int etws_json_escape_string(const char *in, char *out, size_t out_cap);

/* Format UTC unix_ms + tz_offset_min as ISO-8601 string (or "unknown" if unix_ms <= 0). */
int etws_api_format_iso_time(int64_t unix_ms, int tz_offset_min, char *out, size_t out_cap);

/* Render payload template with {{type}}, {{category}}, {{msg_id}}, {{serial}}, {{text}},
 * {{time_iso}}, {{is_test}}, {{simulated}}.
 * Returns bytes written (excluding NUL) or negative errno. */
int etws_api_render_payload(const char *tpl, const etws_alert_t *alert, int tz_offset_min,
			    char *out, size_t out_cap);

/* Build complete HTTP request from cfg + alert. Returns 0 or negative errno. */
int etws_api_build_request(const etws_config_t *cfg, const etws_alert_t *alert,
			   etws_http_req_t *req);

/* Execute API call via injectable transport. Returns 0 on HTTP 2xx, negative errno on transport or HTTP error. */
int etws_api_execute(const etws_config_t *cfg, const etws_alert_t *alert,
		     const etws_http_transport_t *transport, etws_http_resp_t *resp);

#ifdef ESP_PLATFORM
/* Default ESP-IDF esp_http_client transport (etws_transport_esp.c). */
const etws_http_transport_t *etws_transport_esp_default(void);
#endif

#ifdef __cplusplus
}
#endif

#endif /* ETWS_API_H_ */
