/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Home Assistant / configurable Web API request builder and RFC 8259 JSON string escaping. */
#include "etws_api.h"

#include <errno.h>
#include <stdio.h>
#include <string.h>

#include "etws_rx.h"

static bool is_cont(uint8_t b)
{
	return (b & 0xC0U) == 0x80U;
}

static size_t valid_utf8_seq_len(const uint8_t *p)
{
	uint8_t b0 = p[0];
	if (b0 < 0x80U) return 1U;
	if (b0 >= 0xC2U && b0 <= 0xDFU) {
		if (is_cont(p[1])) return 2U;
		return 0U;
	}
	if (b0 == 0xE0U) {
		if (p[1] >= 0xA0U && p[1] <= 0xBFU && is_cont(p[2])) return 3U;
		return 0U;
	}
	if ((b0 >= 0xE1U && b0 <= 0xECU) || b0 == 0xEEU || b0 == 0xEFU) {
		if (is_cont(p[1]) && is_cont(p[2])) return 3U;
		return 0U;
	}
	if (b0 == 0xEDU) {
		if (p[1] >= 0x80U && p[1] <= 0x9FU && is_cont(p[2])) return 3U;
		return 0U;
	}
	if (b0 == 0xF0U) {
		if (p[1] >= 0x90U && p[1] <= 0xBFU && is_cont(p[2]) && is_cont(p[3])) return 4U;
		return 0U;
	}
	if (b0 >= 0xF1U && b0 <= 0xF3U) {
		if (is_cont(p[1]) && is_cont(p[2]) && is_cont(p[3])) return 4U;
		return 0U;
	}
	if (b0 == 0xF4U) {
		if (p[1] >= 0x80U && p[1] <= 0x8FU && is_cont(p[2]) && is_cont(p[3])) return 4U;
		return 0U;
	}
	return 0U;
}

int etws_json_escape_string(const char *in, char *out, size_t out_cap)
{
	if (!out || out_cap == 0) return -EINVAL;
	out[0] = '\0';
	if (!in) return 0;

	const uint8_t *p = (const uint8_t *)in;
	size_t pos = 0;

	while (*p != '\0') {
		char esc[7];
		const char *src = NULL;
		size_t n = 0;

		if (*p < 0x80U) {
			uint8_t c = *p;
			switch (c) {
			case '"':  src = "\\\""; n = 2U; break;
			case '\\': src = "\\\\"; n = 2U; break;
			case '\b': src = "\\b";  n = 2U; break;
			case '\f': src = "\\f";  n = 2U; break;
			case '\n': src = "\\n";  n = 2U; break;
			case '\r': src = "\\r";  n = 2U; break;
			case '\t': src = "\\t";  n = 2U; break;
			default:
				if (c < 0x20U) {
					(void)snprintf(esc, sizeof(esc), "\\u%04x", (unsigned)c);
					src = esc;
					n = 6U;
				} else {
					esc[0] = (char)c;
					src = esc;
					n = 1U;
				}
				break;
			}
			p += 1U;
		} else {
			size_t ulen = valid_utf8_seq_len(p);
			if (ulen > 0U) {
				src = (const char *)p;
				n = ulen;
				p += ulen;
			} else {
				src = "\\ufffd";
				n = 6U;
				p += 1U;
			}
		}

		if (pos + n >= out_cap) {
			out[pos] = '\0';
			return -ENOSPC;
		}
		memcpy(out + pos, src, n);
		pos += n;
	}

	out[pos] = '\0';
	return (int)pos;
}

/* Howard Hinnant's civil_from_days algorithm (pure integer, no locale/TZ global state). */
static void civil_from_days(int64_t z, int *year, unsigned *month, unsigned *day)
{
	z += 719468;
	int64_t era = (z >= 0 ? z : z - 146096) / 146097;
	uint64_t doe = (uint64_t)(z - era * 146097);
	uint64_t yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
	int64_t y = (int64_t)yoe + era * 400;
	uint64_t doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
	uint64_t mp = (5 * doy + 2) / 153;
	uint64_t d = doy - (153 * mp + 2) / 5 + 1;
	uint64_t m = mp + (mp < 10 ? 3 : (uint64_t)-9);
	y += (m <= 2);
	*year = (int)y;
	*month = (unsigned)m;
	*day = (unsigned)d;
}

int etws_api_format_iso_time(int64_t unix_ms, int tz_offset_min, char *out, size_t out_cap)
{
	if (!out || out_cap == 0) return -EINVAL;
	if (unix_ms <= 0) {
		int n = snprintf(out, out_cap, "unknown");
		return (n < 0 || (size_t)n >= out_cap) ? -ENOSPC : n;
	}

	int64_t local_ms = unix_ms + (int64_t)tz_offset_min * INT64_C(60000);
	int64_t total_sec = local_ms / INT64_C(1000);
	if (local_ms % INT64_C(1000) < 0) total_sec--;

	int64_t days = total_sec / INT64_C(86400);
	int64_t rem_sec = total_sec % INT64_C(86400);
	if (rem_sec < 0) {
		rem_sec += INT64_C(86400);
		days--;
	}

	int year = 1970;
	unsigned month = 1, day = 1;
	civil_from_days(days, &year, &month, &day);

	unsigned hour = (unsigned)(rem_sec / 3600);
	unsigned min = (unsigned)((rem_sec % 3600) / 60);
	unsigned sec = (unsigned)(rem_sec % 60);

	int n;
	if (tz_offset_min == 0) {
		n = snprintf(out, out_cap, "%04d-%02u-%02uT%02u:%02u:%02uZ",
			     year, month, day, hour, min, sec);
	} else {
		int abs_tz = tz_offset_min < 0 ? -tz_offset_min : tz_offset_min;
		char sign = tz_offset_min < 0 ? '-' : '+';
		n = snprintf(out, out_cap, "%04d-%02u-%02uT%02u:%02u:%02u%c%02d:%02d",
			     year, month, day, hour, min, sec,
			     sign, abs_tz / 60, abs_tz % 60);
	}
	return (n < 0 || (size_t)n >= out_cap) ? -ENOSPC : n;
}

static int append_str(char *out, size_t out_cap, size_t *pos, const char *s)
{
	size_t n = strlen(s);
	if (*pos + n >= out_cap) return -ENOSPC;
	memcpy(out + *pos, s, n);
	*pos += n;
	out[*pos] = '\0';
	return 0;
}

int etws_api_render_payload(const char *tpl, const etws_alert_t *alert, int tz_offset_min,
			    char *out, size_t out_cap)
{
	if (!out || out_cap == 0 || !alert) return -EINVAL;
	out[0] = '\0';
	if (!tpl || tpl[0] == '\0') return 0;

	char escaped_text[ETWS_TEXT_MAX * 2U];
	int esc_rc = etws_json_escape_string(alert->text_utf8, escaped_text, sizeof(escaped_text));
	if (esc_rc < 0) return esc_rc;

	char cat_buf[48];
	(void)etws_json_escape_string(etws_category_name(alert->category), cat_buf, sizeof(cat_buf));

	char msg_id_buf[16];
	(void)snprintf(msg_id_buf, sizeof(msg_id_buf), "0x%04X", (unsigned)alert->message_id);

	char serial_buf[16];
	(void)snprintf(serial_buf, sizeof(serial_buf), "0x%04X", (unsigned)alert->serial_number);

	int64_t ts_ms = alert->rx_unix_ms > 0 ? alert->rx_unix_ms : etws_clock_now_unix_ms();
	char time_buf[40];
	(void)etws_api_format_iso_time(ts_ms, tz_offset_min, time_buf, sizeof(time_buf));

	const char *is_test_str = alert->is_test ? "true" : "false";
	const char *sim_str = alert->simulated ? "true" : "false";

	size_t pos = 0;
	const char *p = tpl;
	while (*p != '\0') {
		if (p[0] == '{' && p[1] == '{') {
			const char *end = strstr(p + 2, "}}");
			if (end != NULL) {
				size_t key_len = (size_t)(end - (p + 2));
				const char *val = NULL;
				if (key_len == 4 && memcmp(p + 2, "type", 4) == 0) val = cat_buf;
				else if (key_len == 8 && memcmp(p + 2, "category", 8) == 0) val = cat_buf;
				else if (key_len == 6 && memcmp(p + 2, "msg_id", 6) == 0) val = msg_id_buf;
				else if (key_len == 6 && memcmp(p + 2, "serial", 6) == 0) val = serial_buf;
				else if (key_len == 4 && memcmp(p + 2, "text", 4) == 0) val = escaped_text;
				else if (key_len == 8 && memcmp(p + 2, "time_iso", 8) == 0) val = time_buf;
				else if (key_len == 7 && memcmp(p + 2, "is_test", 7) == 0) val = is_test_str;
				else if (key_len == 9 && memcmp(p + 2, "simulated", 9) == 0) val = sim_str;

				if (val != NULL) {
					int rc = append_str(out, out_cap, &pos, val);
					if (rc != 0) return rc;
					p = end + 2;
					continue;
				}
			}
		}

		if (pos + 1U >= out_cap) return -ENOSPC;
		out[pos++] = *p++;
		out[pos] = '\0';
	}

	return (int)pos;
}

static size_t bounded_strlen(const char *s, size_t max)
{
	size_t n = 0;
	while (n < max && s[n] != '\0') n++;
	return n;
}

static void add_header(etws_http_req_t *req, const char *name, const char *value)
{
	if (!req || !name || !name[0] || !value) return;
	if (req->num_headers >= ETWS_HTTP_MAX_HEADERS) return;
	etws_http_header_t *h = &req->headers[req->num_headers++];
	size_t nlen = bounded_strlen(name, sizeof(h->name) - 1U);
	memcpy(h->name, name, nlen);
	h->name[nlen] = '\0';
	size_t vlen = bounded_strlen(value, sizeof(h->value) - 1U);
	memcpy(h->value, value, vlen);
	h->value[vlen] = '\0';
}

int etws_api_build_request(const etws_config_t *cfg, const etws_alert_t *alert,
			   etws_http_req_t *req)
{
	if (!cfg || !alert || !req) return -EINVAL;
	if (cfg->api_url[0] == '\0') return -EINVAL;

	memset(req, 0, sizeof(*req));
	size_t ulen = bounded_strlen(cfg->api_url, sizeof(req->url) - 1U);
	memcpy(req->url, cfg->api_url, ulen);
	req->url[ulen] = '\0';

	const char *method = cfg->api_method[0] ? cfg->api_method : "POST";
	size_t mlen = bounded_strlen(method, sizeof(req->method) - 1U);
	memcpy(req->method, method, mlen);
	req->method[mlen] = '\0';

	req->timeout_ms = cfg->timeout_ms >= 200U ? cfg->timeout_ms : 5000U;

	if (strcmp(req->method, "GET") != 0) {
		int blen = etws_api_render_payload(cfg->payload_tpl, alert,
						   cfg->rule.tz_offset_min,
						   req->body, sizeof(req->body));
		if (blen < 0) return blen;
		req->body_len = (size_t)blen;
		add_header(req, "Content-Type", "application/json");
	}

	if (cfg->api_bearer[0] != '\0') {
		char auth[ETWS_HTTP_HDR_VAL_MAX];
		int n = snprintf(auth, sizeof(auth), "Bearer %s", cfg->api_bearer);
		if (n < 0 || (size_t)n >= sizeof(auth)) return -ENOSPC;
		add_header(req, "Authorization", auth);
	}

	if (cfg->extra_hdr_name[0] != '\0') {
		add_header(req, cfg->extra_hdr_name, cfg->extra_hdr_val);
	}

	return 0;
}

int etws_api_execute(const etws_config_t *cfg, const etws_alert_t *alert,
		     const etws_http_transport_t *transport, etws_http_resp_t *resp)
{
	if (!cfg || !alert || !transport || !transport->send) return -EINVAL;

	etws_http_req_t req;
	int rc = etws_api_build_request(cfg, alert, &req);
	if (rc != 0) return rc;

	etws_http_resp_t local_resp;
	memset(&local_resp, 0, sizeof(local_resp));

	rc = transport->send(&req, &local_resp, transport->ctx);
	if (resp) *resp = local_resp;

	if (rc != 0) return rc;
	if (local_resp.err < 0) return local_resp.err;
	if (local_resp.status_code < 200 || local_resp.status_code >= 300) return -EIO;
	return 0;
}
