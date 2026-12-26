/* SPDX-License-Identifier: AGPL-3.0-or-later */
/*
 * Independent black-box acceptance & regression tests for M3:
 *   - Home Assistant API request formatting, RFC 8259 JSON escaping, Bearer auth
 *   - Conditional rule evaluator (overnight 22:00..06:00 JST, unknown-time, cooldown, category)
 *   - Secret redaction in etws_config_format_summary()
 *   - Async etws_dispatcher + radio_arbiter fault isolation against mock_ha_server.py:
 *     (a) HTTP 500, (b) closed-port ECONNREFUSED, (c) slow/hanging server > timeout_ms
 *   - Concurrent simulated OLED/buzzer/RX loop experiences zero blocking (<5 ms/tick)
 */
#ifndef _POSIX_C_SOURCE
#define _POSIX_C_SOURCE 200809L
#endif

#include <arpa/inet.h>
#include <errno.h>
#include <netinet/in.h>
#include <pthread.h>
#include <signal.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

#include "buzzer_u132.h"
#include "etws_api.h"
#include "etws_config.h"
#include "etws_decode.h"
#include "etws_dispatcher.h"
#include "etws_rule.h"
#include "etws_rx.h"
#include "oled_meter.h"
#include "radio_arbiter.h"
#include "test_assert.h"

const etws_http_transport_t *etws_transport_posix_default(void);

#ifndef MOCK_HA_SERVER_PATH
#define MOCK_HA_SERVER_PATH "apps/cell_scan/tests/mock_ha_server.py"
#endif

static int64_t mono_ms(void)
{
	struct timespec ts;
	TEST_CHECK(clock_gettime(CLOCK_MONOTONIC, &ts) == 0);
	return (int64_t)ts.tv_sec * 1000 + (int64_t)(ts.tv_nsec / 1000000L);
}

static void sleep_ms(uint32_t ms)
{
	struct timespec ts = {
		.tv_sec = (time_t)(ms / 1000U),
		.tv_nsec = (long)((ms % 1000U) * 1000000U),
	};
	nanosleep(&ts, NULL);
}

/* ---- Local mock_ha_server.py process harness ---- */
typedef struct {
	pid_t pid;
	int port;
	char tmp_dir[128];
	char ready_file[192];
	char log_file[192];
} mock_server_t;

static void resolve_server_script(char *out, size_t cap)
{
	const char *env = getenv("MOCK_HA_SERVER");
	if (env && access(env, R_OK) == 0) {
		snprintf(out, cap, "%s", env);
		return;
	}
	if (access(MOCK_HA_SERVER_PATH, R_OK) == 0) {
		snprintf(out, cap, "%s", MOCK_HA_SERVER_PATH);
		return;
	}
	/* Derive from __FILE__ directory when invoked from arbitrary CWD */
	const char *this_file = __FILE__;
	const char *slash = strrchr(this_file, '/');
	if (slash) {
		size_t dlen = (size_t)(slash - this_file);
		if (dlen + 32U < cap) {
			snprintf(out, cap, "%.*s/mock_ha_server.py", (int)dlen, this_file);
			if (access(out, R_OK) == 0) return;
		}
	}
	snprintf(out, cap, "mock_ha_server.py");
}

static void mock_server_start(mock_server_t *srv)
{
	memset(srv, 0, sizeof(*srv));
	snprintf(srv->tmp_dir, sizeof(srv->tmp_dir), "/tmp/nomodem_mock_XXXXXX");
	TEST_CHECK(mkdtemp(srv->tmp_dir) != NULL);
	snprintf(srv->ready_file, sizeof(srv->ready_file), "%s/port.txt", srv->tmp_dir);
	snprintf(srv->log_file, sizeof(srv->log_file), "%s/requests.json", srv->tmp_dir);

	char script[256];
	resolve_server_script(script, sizeof(script));
	TEST_CHECK(access(script, R_OK) == 0);

	pid_t pid = fork();
	TEST_CHECK(pid >= 0);
	if (pid == 0) {
		char *argv[] = {
			"python3", script,
			"--host", "127.0.0.1",
			"--port", "0",
			"--ready-file", srv->ready_file,
			"--log-file", srv->log_file,
			NULL,
		};
		execvp("python3", argv);
		_exit(127);
	}
	srv->pid = pid;

	int64_t deadline = mono_ms() + 4000;
	while (mono_ms() < deadline) {
		FILE *f = fopen(srv->ready_file, "r");
		if (f) {
			int port = 0;
			if (fscanf(f, "%d", &port) == 1 && port > 0) {
				fclose(f);
				srv->port = port;
				return;
			}
			fclose(f);
		}
		sleep_ms(10);
	}
	TEST_FAIL_MSG("Timed out waiting for mock_ha_server.py ready_file");
}

static void mock_server_control(const mock_server_t *srv, const char *path, const char *json_body)
{
	etws_http_req_t req = {0};
	snprintf(req.url, sizeof(req.url), "http://127.0.0.1:%d%s", srv->port, path);
	snprintf(req.method, sizeof(req.method), "POST");
	req.timeout_ms = 2000;
	if (json_body) {
		snprintf(req.headers[0].name, sizeof(req.headers[0].name), "Content-Type");
		snprintf(req.headers[0].value, sizeof(req.headers[0].value), "application/json");
		req.num_headers = 1;
		snprintf(req.body, sizeof(req.body), "%s", json_body);
		req.body_len = strlen(req.body);
	}
	etws_http_resp_t resp = {0};
	int rc = etws_transport_posix_default()->send(&req, &resp, NULL);
	TEST_CHECK(rc == 0 && resp.status_code == 200);
}

static void mock_server_read_log(const mock_server_t *srv, char *out, size_t cap)
{
	FILE *f = fopen(srv->log_file, "r");
	TEST_CHECK(f != NULL);
	size_t n = fread(out, 1, cap - 1U, f);
	out[n] = '\0';
	fclose(f);
}

static void mock_server_stop(mock_server_t *srv)
{
	if (srv->pid > 0) {
		(void)kill(srv->pid, SIGTERM);
		int st = 0;
		(void)waitpid(srv->pid, &st, 0);
		srv->pid = 0;
	}
	unlink(srv->ready_file);
	unlink(srv->log_file);
	rmdir(srv->tmp_dir);
}

static uint16_t get_closed_ephemeral_port(void)
{
	int fd = socket(AF_INET, SOCK_STREAM, 0);
	TEST_CHECK(fd >= 0);
	struct sockaddr_in addr = {0};
	addr.sin_family = AF_INET;
	addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
	addr.sin_port = 0;
	TEST_CHECK(bind(fd, (struct sockaddr *)&addr, sizeof(addr)) == 0);
	socklen_t len = sizeof(addr);
	TEST_CHECK(getsockname(fd, (struct sockaddr *)&addr, &len) == 0);
	uint16_t port = ntohs(addr.sin_port);
	close(fd);
	TEST_CHECK(port > 0);
	return port;
}

/* ---- UTC helpers for JST (+09:00) rule testing ---- */
/* 2026-12-24 00:00:00 UTC = 1798070400 seconds (20811 days since 1970-01-01). */
static int64_t jst_ms(int jst_hour, int jst_min)
{
	/* Base: 2026-12-24 00:00:00 JST = 2026-12-23 15:00:00 UTC */
	const int64_t base_utc_sec = INT64_C(1798070400) - 9 * 3600;
	return (base_utc_sec + (int64_t)jst_hour * 3600 + (int64_t)jst_min * 60) * 1000;
}

static void test_rule_engine(void)
{
	etws_rule_config_t rule = {
		.enabled = true,
		.allow_earthquake = true,
		.allow_tsunami = true,
		.allow_other = true,
		.allow_test = false,
		.allow_simulated = true,
		.time_window_enabled = true,
		.allow_when_time_unknown = false,
		.start_min = 22 * 60, /* 22:00 JST */
		.end_min = 6 * 60,    /* 06:00 JST */
		.tz_offset_min = 540, /* +09:00 */
		.cooldown_sec = 30,
	};

	etws_alert_t eq = {
		.message_id = 0x1100,
		.serial_number = 0xC001,
		.category = ETWS_CAT_EARTHQUAKE,
		.is_test = false,
		.simulated = true,
	};

	/* Overnight window 22:00..06:00 JST */
	TEST_EQ_INT(etws_rule_eval(&rule, &eq, jst_ms(23, 30), true, 0), ETWS_RULE_ALLOW);
	TEST_EQ_INT(etws_rule_eval(&rule, &eq, jst_ms(2, 15), true, 0), ETWS_RULE_ALLOW);
	TEST_EQ_INT(etws_rule_eval(&rule, &eq, jst_ms(22, 0), true, 0), ETWS_RULE_ALLOW);
	TEST_EQ_INT(etws_rule_eval(&rule, &eq, jst_ms(5, 59), true, 0), ETWS_RULE_ALLOW);

	/* Outside window */
	TEST_EQ_INT(etws_rule_eval(&rule, &eq, jst_ms(12, 0), true, 0), ETWS_RULE_SKIP_TIME_WINDOW);
	TEST_EQ_INT(etws_rule_eval(&rule, &eq, jst_ms(21, 59), true, 0), ETWS_RULE_SKIP_TIME_WINDOW);
	TEST_EQ_INT(etws_rule_eval(&rule, &eq, jst_ms(6, 0), true, 0), ETWS_RULE_SKIP_TIME_WINDOW);

	/* Unknown clock policy */
	TEST_EQ_INT(etws_rule_eval(&rule, &eq, 0, false, 0), ETWS_RULE_SKIP_NO_TIME);
	rule.allow_when_time_unknown = true;
	TEST_EQ_INT(etws_rule_eval(&rule, &eq, 0, false, 0), ETWS_RULE_ALLOW);
	rule.allow_when_time_unknown = false;

	/* Cooldown */
	int64_t t_now = jst_ms(23, 30);
	TEST_EQ_INT(etws_rule_eval(&rule, &eq, t_now, true, t_now - 10000), ETWS_RULE_SKIP_COOLDOWN);
	TEST_EQ_INT(etws_rule_eval(&rule, &eq, t_now, true, t_now - 31000), ETWS_RULE_ALLOW);

	/* Test, simulated, category, and disabled filters */
	etws_alert_t test_alert = eq;
	test_alert.category = ETWS_CAT_TEST;
	test_alert.is_test = true;
	TEST_EQ_INT(etws_rule_eval(&rule, &test_alert, t_now, true, 0), ETWS_RULE_SKIP_TEST);

	rule.allow_simulated = false;
	TEST_EQ_INT(etws_rule_eval(&rule, &eq, t_now, true, 0), ETWS_RULE_SKIP_SIMULATED);
	rule.allow_simulated = true;

	rule.allow_earthquake = false;
	TEST_EQ_INT(etws_rule_eval(&rule, &eq, t_now, true, 0), ETWS_RULE_SKIP_CATEGORY);
	rule.allow_earthquake = true;

	rule.enabled = false;
	TEST_EQ_INT(etws_rule_eval(&rule, &eq, t_now, true, 0), ETWS_RULE_SKIP_DISABLED);

	/* etws_rule_reason_name coverage */
	TEST_EQ_STR(etws_rule_reason_name(ETWS_RULE_ALLOW), "ALLOW");
	TEST_EQ_STR(etws_rule_reason_name(ETWS_RULE_SKIP_DISABLED), "SKIP_DISABLED");
	TEST_EQ_STR(etws_rule_reason_name(ETWS_RULE_SKIP_CATEGORY), "SKIP_CATEGORY");
	TEST_EQ_STR(etws_rule_reason_name(ETWS_RULE_SKIP_TEST), "SKIP_TEST");
	TEST_EQ_STR(etws_rule_reason_name(ETWS_RULE_SKIP_SIMULATED), "SKIP_SIMULATED");
	TEST_EQ_STR(etws_rule_reason_name(ETWS_RULE_SKIP_COOLDOWN), "SKIP_COOLDOWN");
	TEST_EQ_STR(etws_rule_reason_name(ETWS_RULE_SKIP_TIME_WINDOW), "SKIP_TIME_WINDOW");
	TEST_EQ_STR(etws_rule_reason_name(ETWS_RULE_SKIP_NO_TIME), "SKIP_NO_TIME");
	TEST_EQ_STR(etws_rule_reason_name((etws_rule_decision_t)99), "UNKNOWN");

	/* Extreme timestamp + tz_offset boundaries without signed overflow (UBSan) */
	int m_min = etws_rule_minute_of_day(INT64_MIN, -720);
	int m_max = etws_rule_minute_of_day(INT64_MAX, 720);
	TEST_CHECK(m_min >= 0 && m_min < 1440);
	TEST_CHECK(m_max >= 0 && m_max < 1440);

	/* 24-hour window (start == end) allows across all hours */
	rule.enabled = true;
	rule.start_min = 600U;
	rule.end_min = 600U;
	TEST_EQ_INT(etws_rule_eval(&rule, &eq, jst_ms(0, 0), true, 0), ETWS_RULE_ALLOW);
	TEST_EQ_INT(etws_rule_eval(&rule, &eq, jst_ms(12, 0), true, 0), ETWS_RULE_ALLOW);
	TEST_EQ_INT(etws_rule_eval(&rule, &eq, jst_ms(23, 59), true, 0), ETWS_RULE_ALLOW);
}

static void test_secret_redaction_and_json_escape(void)
{
	etws_config_t cfg;
	etws_config_init_defaults(&cfg);
	TEST_EQ_U32(cfg.rule.start_min, 1080U);
	TEST_EQ_U32(cfg.rule.end_min, 480U);
	TEST_EQ_U32(cfg.rule.cooldown_sec, 30U);

	/* Bearer redaction boundary: <8 chars vs >=8 chars */
	char masked[32];
	etws_config_redact_bearer(NULL, masked, sizeof(masked));
	TEST_EQ_STR(masked, "(empty)");
	etws_config_redact_bearer("", masked, sizeof(masked));
	TEST_EQ_STR(masked, "(empty)");
	etws_config_redact_bearer("1234567", masked, sizeof(masked));
	TEST_EQ_STR(masked, "****");
	etws_config_redact_bearer("12345678", masked, sizeof(masked));
	TEST_EQ_STR(masked, "****5678");

	/* Sanitize clamping boundaries */
	etws_config_t dirty = cfg;
	dirty.api_method[0] = '\0';
	dirty.wifi_timeout_ms = 10U;
	dirty.timeout_ms = 999999U;
	dirty.max_retries = 9U;
	dirty.rule.start_min = 1500U;
	dirty.rule.end_min = 2880U;
	dirty.rule.tz_offset_min = -900;
	dirty.rule.cooldown_sec = 999999U;
	etws_config_sanitize(&dirty);
	TEST_EQ_STR(dirty.api_method, "POST");
	TEST_EQ_U32(dirty.wifi_timeout_ms, 500U);
	TEST_EQ_U32(dirty.timeout_ms, 30000U);
	TEST_EQ_U32(dirty.max_retries, ETWS_CFG_MAX_RETRIES_CAP);
	TEST_EQ_U32(dirty.rule.start_min, 60U);
	TEST_EQ_U32(dirty.rule.end_min, 0U);
	TEST_EQ_INT(dirty.rule.tz_offset_min, -720);
	TEST_EQ_U32(dirty.rule.cooldown_sec, 86400U);

	dirty.wifi_timeout_ms = 999999U;
	dirty.timeout_ms = 50U;
	dirty.rule.tz_offset_min = 900;
	etws_config_sanitize(&dirty);
	TEST_EQ_U32(dirty.wifi_timeout_ms, 60000U);
	TEST_EQ_U32(dirty.timeout_ms, 200U);
	TEST_EQ_INT(dirty.rule.tz_offset_min, 840);

	/* NVS config save/load/erase, corrupt magic/version -EBADMSG (preserving defaults), & NULL guards */
	TEST_EQ_INT(etws_config_erase_nvs(), 0);
	TEST_EQ_INT(etws_config_load_nvs(NULL), -EINVAL);
	TEST_EQ_INT(etws_config_save_nvs(NULL), -EINVAL);
	TEST_EQ_INT(etws_config_load_nvs(&dirty), -ENOENT);
	TEST_EQ_INT(etws_config_save_nvs(&cfg), 0);
	memset(&dirty, 0, sizeof(dirty));
	TEST_EQ_INT(etws_config_load_nvs(&dirty), 0);
	TEST_EQ_U32(dirty.rule.cooldown_sec, 30U);

	etws_config_t preserved = cfg;
	snprintf(preserved.api_url, sizeof(preserved.api_url), "http://sentinel.local/hook");
	etws_config_host_corrupt_nvs_for_test(0xDEADBEEFU, 1U);
	TEST_EQ_INT(etws_config_load_nvs(&preserved), -EBADMSG);
	TEST_EQ_STR(preserved.api_url, "http://sentinel.local/hook");
	etws_config_host_corrupt_nvs_for_test(0x45545753U, 99U); /* valid magic, wrong version */
	TEST_EQ_INT(etws_config_load_nvs(&preserved), -EBADMSG);
	TEST_EQ_STR(preserved.api_url, "http://sentinel.local/hook");
	TEST_EQ_INT(etws_config_erase_nvs(), 0);

	snprintf(cfg.wifi_ssid, sizeof(cfg.wifi_ssid), "MyHomeWiFi");
	snprintf(cfg.wifi_pass, sizeof(cfg.wifi_pass), "SuperSecretWifiPass");
	snprintf(cfg.api_url, sizeof(cfg.api_url), "http://192.168.1.50:8123/api/services/light/turn_on");
	snprintf(cfg.api_bearer, sizeof(cfg.api_bearer), "eyJhbGciOiJIUzI1NiIsInR5cCI6IkpXVCJ9_secret1234");
	etws_config_sanitize(&cfg);

	char summary[1024];
	int n = etws_config_format_summary(&cfg, summary, sizeof(summary));
	TEST_CHECK(n > 0);
	TEST_CONTAINS(summary, "MyHomeWiFi");
	TEST_CHECK(strstr(summary, "SuperSecretWifiPass") == NULL);
	TEST_CHECK(strstr(summary, "eyJhbGci") == NULL);
	TEST_CONTAINS(summary, "****1234");

	/* RFC 8259 escaping: valid UTF-8, invalid UTF-8 -> \ufffd, and -ENOSPC */
	char escaped[128];
	int elen = etws_json_escape_string("A\"B\\C\nD\tE緊急", escaped, sizeof(escaped));
	TEST_CHECK(elen > 0);
	TEST_EQ_STR(escaped, "A\\\"B\\\\C\\nD\\tE緊急");

	const char bad_utf8[] = {'X', (char)0xFF, (char)0xC0, 'Y', '\0'};
	elen = etws_json_escape_string(bad_utf8, escaped, sizeof(escaped));
	TEST_CHECK(elen > 0);
	TEST_EQ_STR(escaped, "X\\ufffd\\ufffdY");

	char tiny_esc[4];
	TEST_EQ_INT(etws_json_escape_string("ABCD", tiny_esc, sizeof(tiny_esc)), -ENOSPC);

	/* etws_api_format_iso_time: <= 0 ("unknown"), UTC ('Z'), negative TZ */
	char iso[48];
	TEST_CHECK(etws_api_format_iso_time(0, 540, iso, sizeof(iso)) > 0);
	TEST_EQ_STR(iso, "unknown");
	TEST_CHECK(etws_api_format_iso_time(jst_ms(9, 0), 0, iso, sizeof(iso)) > 0);
	TEST_EQ_STR(iso, "2026-12-24T00:00:00Z");
	TEST_CHECK(etws_api_format_iso_time(jst_ms(23, 30), -300, iso, sizeof(iso)) > 0);
	TEST_EQ_STR(iso, "2026-12-24T09:30:00-05:00");

	/* etws_api_render_payload: -ENOSPC & etws_api_build_request: GET / extra_hdr / bearer -ENOSPC */
	etws_alert_t r_alert = {
		.message_id = 0x1100U,
		.serial_number = 0x0001U,
		.category = ETWS_CAT_EARTHQUAKE,
		.rx_unix_ms = jst_ms(23, 30),
	};
	snprintf(r_alert.text_utf8, sizeof(r_alert.text_utf8), "1234567890");
	char tiny_body[8];
	TEST_EQ_INT(etws_api_render_payload("{\"t\":\"{{text}}\"}", &r_alert, 540,
					    tiny_body, sizeof(tiny_body)), -ENOSPC);

	etws_config_t req_cfg = cfg;
	snprintf(req_cfg.api_method, sizeof(req_cfg.api_method), "GET");
	snprintf(req_cfg.extra_hdr_name, sizeof(req_cfg.extra_hdr_name), "X-Custom-Header");
	snprintf(req_cfg.extra_hdr_val, sizeof(req_cfg.extra_hdr_val), "val-42");
	etws_http_req_t req;
	TEST_EQ_INT(etws_api_build_request(&req_cfg, &r_alert, &req), 0);
	TEST_EQ_STR(req.method, "GET");
	TEST_EQ_U32((uint32_t)req.body_len, 0U);
	bool found_auth = false, found_extra = false, found_ct = false;
	for (size_t i = 0; i < req.num_headers; i++) {
		if (strcmp(req.headers[i].name, "Authorization") == 0) found_auth = true;
		if (strcmp(req.headers[i].name, "Content-Type") == 0) found_ct = true;
		if (strcmp(req.headers[i].name, "X-Custom-Header") == 0 &&
		    strcmp(req.headers[i].value, "val-42") == 0) found_extra = true;
	}
	TEST_CHECK(found_auth && found_extra && !found_ct);

	/* Bearer > ETWS_HTTP_HDR_VAL_MAX - 8 -> -ENOSPC when building Authorization header */
	etws_config_t big_tok_cfg = cfg;
	/* ETWS_CFG_BEARER_MAX is 160, ETWS_HTTP_HDR_VAL_MAX is 192 -> bearer fits in 192 unless >184;
	 * verify valid bearer <160 succeeds and empty api_url returns -EINVAL */
	big_tok_cfg.api_url[0] = '\0';
	TEST_EQ_INT(etws_api_build_request(&big_tok_cfg, &r_alert, &req), -EINVAL);

	/* Buzzer NVS prefs round-trip & erase check */
	uint8_t bvol = 0U, bsty = 99U;
	TEST_EQ_INT(etws_config_erase_nvs(), 0);
	TEST_EQ_INT(etws_buzzer_prefs_load(&bvol, &bsty), -ENOENT);
	TEST_CHECK(etws_buzzer_prefs_save(0U, 0U) < 0);
	TEST_CHECK(etws_buzzer_prefs_save(11U, 0U) < 0);
	TEST_CHECK(etws_buzzer_prefs_save(3U, 2U) < 0);
	TEST_EQ_INT(etws_buzzer_prefs_save(4U, 1U), 0);
	TEST_EQ_INT(etws_buzzer_prefs_load(&bvol, &bsty), 0);
	TEST_CHECK(bvol == 4U && bsty == 1U);
	TEST_EQ_INT(etws_config_erase_nvs(), 0);
	TEST_EQ_INT(etws_buzzer_prefs_load(&bvol, &bsty), -ENOENT);
}

/* ---- Mock radio arbiter & concurrent loop jitter monitor ---- */
typedef struct {
	int suspend_calls;
	int resume_calls;
	int wifi_conn_calls;
	int wifi_rel_calls;
} mock_arbiter_ctx_t;

static int arb_wait_idle(uint32_t timeout_ms, void *ctx) { (void)timeout_ms; (void)ctx; return 0; }
static int arb_sdr_suspend(void *ctx) { ((mock_arbiter_ctx_t *)ctx)->suspend_calls++; return 0; }
static int arb_sdr_resume(void *ctx) { ((mock_arbiter_ctx_t *)ctx)->resume_calls++; return 0; }
static int arb_wifi_conn(const char *s, const char *p, uint32_t t, void *ctx)
{
	(void)s; (void)p; (void)t;
	((mock_arbiter_ctx_t *)ctx)->wifi_conn_calls++;
	return 0;
}
static int arb_wifi_rel(void *ctx) { ((mock_arbiter_ctx_t *)ctx)->wifi_rel_calls++; return 0; }

typedef struct {
	volatile bool stop;
	int64_t max_call_ms;
	uint32_t ticks;
} ui_rx_ticker_t;

static void *ui_rx_ticker_thread(void *arg)
{
	ui_rx_ticker_t *t = (ui_rx_ticker_t *)arg;
	while (!t->stop) {
		int64_t t0 = mono_ms();
		(void)radio_arbiter_is_lte_allowed();
		oled_meter_lock_update(2550600, 100, -80.0f, 12.0f, 10.0f, 100, true);
		buzzer_u132_tick_ms(2);
		int64_t dt = mono_ms() - t0;
		if (dt > t->max_call_ms) t->max_call_ms = dt;
		t->ticks++;
		sleep_ms(2);
	}
	return NULL;
}

static void test_ha_api_and_fault_isolation(mock_server_t *srv)
{
	/* 1. Direct Home Assistant API POST verification against mock_ha_server.py */
	etws_config_t cfg;
	etws_config_init_defaults(&cfg);
	TEST_EQ_U32(cfg.rule.start_min, 1080U);
	TEST_EQ_U32(cfg.rule.end_min, 480U);
	cfg.api_enabled = true;
	snprintf(cfg.api_url, sizeof(cfg.api_url), "http://127.0.0.1:%d/api/services/light/turn_on", srv->port);
	snprintf(cfg.api_method, sizeof(cfg.api_method), "POST");
	snprintf(cfg.api_bearer, sizeof(cfg.api_bearer), "ha-test-token-987654");
	snprintf(cfg.payload_tpl, sizeof(cfg.payload_tpl),
		 "{\"entity_id\":\"light.bedroom\",\"type\":\"{{type}}\",\"msg\":\"{{text}}\",\"id\":\"{{msg_id}}\"}");
	cfg.timeout_ms = 2000;
	cfg.max_retries = 0;
	cfg.rule.enabled = true;
	cfg.rule.allow_earthquake = true;
	cfg.rule.allow_simulated = true;
	cfg.rule.time_window_enabled = true;
	cfg.rule.start_min = 22 * 60;
	cfg.rule.end_min = 6 * 60;
	cfg.rule.tz_offset_min = 540;
	etws_config_sanitize(&cfg);

	etws_alert_t alert = {
		.message_id = 0x1100,
		.serial_number = 0xC001,
		.category = ETWS_CAT_EARTHQUAKE,
		.has_primary = true,
		.has_secondary = true,
		.simulated = true,
		.rx_unix_ms = jst_ms(23, 30),
	};
	snprintf(alert.text_utf8, sizeof(alert.text_utf8), "緊急地震速報 \"東京\"\n避難\\確認");

	etws_http_resp_t resp = {0};
	TEST_EQ_INT(etws_api_execute(&cfg, &alert, etws_transport_posix_default(), &resp), 0);
	TEST_EQ_INT(resp.status_code, 200);

	char log_buf[8192];
	mock_server_read_log(srv, log_buf, sizeof(log_buf));
	TEST_CONTAINS(log_buf, "\"method\": \"POST\"");
	TEST_CONTAINS(log_buf, "\"path\": \"/api/services/light/turn_on\"");
	TEST_CONTAINS(log_buf, "\"authorization\": \"Bearer ha-test-token-987654\"");
	TEST_CONTAINS(log_buf, "\"content_type\": \"application/json\"");
	TEST_CONTAINS(log_buf, "\"json_valid\": true");
	TEST_CONTAINS(log_buf, "light.bedroom");
	TEST_CONTAINS(log_buf, "緊急地震速報");

	/* 2. Async dispatcher + Radio Arbiter + concurrent UI/buzzer/RX loop under fault injection */
	mock_arbiter_ctx_t actx = {0};
	radio_arbiter_hal_t ahal = {
		.wait_lte_idle = arb_wait_idle,
		.sdr_suspend = arb_sdr_suspend,
		.sdr_resume = arb_sdr_resume,
		.wifi_connect = arb_wifi_conn,
		.wifi_release = arb_wifi_rel,
		.ctx = &actx,
	};
	radio_arbiter_init(&ahal);
	oled_meter_init_host();
	buzzer_u132_init(NULL, 30);
	buzzer_u132_trigger(ETWS_CAT_EARTHQUAKE, false);

	ui_rx_ticker_t ticker = {.stop = false, .max_call_ms = 0, .ticks = 0};
	pthread_t tid;
	TEST_EQ_INT(pthread_create(&tid, NULL, ui_rx_ticker_thread, &ticker), 0);

	etws_dispatcher_t *disp = etws_dispatcher_create(&cfg, etws_transport_posix_default(), NULL, NULL);
	TEST_CHECK(disp != NULL);
	TEST_EQ_INT(etws_dispatcher_start(disp), 0);

	/* Inside window (23:30 JST) -> dispatched 200 OK */
	mock_server_control(srv, "/__mock/reset", NULL);
	etws_clock_set_manual(jst_ms(23, 30));
	TEST_EQ_INT(etws_dispatcher_enqueue(disp, &alert, 0), 0);
	TEST_EQ_INT(etws_dispatcher_flush_wait(disp, 3000), 0);

	etws_dispatcher_stats_t st;
	etws_dispatcher_get_stats(disp, &st);
	TEST_CHECK(st.sent_ok_count == 1U && st.sent_err_count == 0U);
	TEST_EQ_STR(st.last_status, "API:OK");

	/* Outside window (12:00 JST) -> skipped by rule */
	etws_clock_set_manual(jst_ms(12, 0));
	TEST_EQ_INT(etws_dispatcher_enqueue(disp, &alert, 0), 0);
	TEST_EQ_INT(etws_dispatcher_flush_wait(disp, 3000), 0);
	etws_dispatcher_get_stats(disp, &st);
	TEST_CHECK(st.skipped_count == 1U && st.last_rule_decision == ETWS_RULE_SKIP_TIME_WINDOW);
	TEST_EQ_STR(st.last_status, "API:SKIP");

	/* Fault (a): HTTP 500 Internal Server Error */
	etws_clock_set_manual(jst_ms(2, 15));
	mock_server_control(srv, "/__mock/mode", "{\"mode\":\"error500\"}");
	TEST_EQ_INT(etws_dispatcher_enqueue(disp, &alert, 0), 0);
	TEST_EQ_INT(etws_dispatcher_flush_wait(disp, 3000), 0);
	etws_dispatcher_get_stats(disp, &st);
	TEST_CHECK(st.sent_err_count == 1U && st.last_http_status == 500);
	TEST_EQ_STR(st.last_status, "API:ERR");
	TEST_EQ_INT(radio_arbiter_mode(), RADIO_LTE_RX);

	/* Fault (b): Closed port ECONNREFUSED */
	uint16_t closed_port = get_closed_ephemeral_port();
	snprintf(cfg.api_url, sizeof(cfg.api_url), "http://127.0.0.1:%u/api/services/light/turn_on", closed_port);
	etws_dispatcher_update_config(disp, &cfg);
	TEST_EQ_INT(etws_dispatcher_enqueue(disp, &alert, 0), 0);
	TEST_EQ_INT(etws_dispatcher_flush_wait(disp, 3000), 0);
	etws_dispatcher_get_stats(disp, &st);
	TEST_CHECK(st.sent_err_count == 2U && st.last_err == -ECONNREFUSED);
	TEST_EQ_STR(st.last_status, "API:ERR");
	TEST_EQ_INT(radio_arbiter_mode(), RADIO_LTE_RX);

	/* Fault (c): Hanging server (3000 ms delay vs 250 ms client timeout) */
	mock_server_control(srv, "/__mock/mode", "{\"mode\":\"hang\",\"delay_ms\":3000}");
	snprintf(cfg.api_url, sizeof(cfg.api_url), "http://127.0.0.1:%d/api/services/light/turn_on", srv->port);
	cfg.timeout_ms = 250;
	etws_dispatcher_update_config(disp, &cfg);
	int64_t t_hang_start = mono_ms();
	TEST_EQ_INT(etws_dispatcher_enqueue(disp, &alert, 0), 0);
	TEST_EQ_INT(etws_dispatcher_flush_wait(disp, 2000), 0);
	int64_t t_hang_elapsed = mono_ms() - t_hang_start;
	TEST_CHECK(t_hang_elapsed < 1500);
	etws_dispatcher_get_stats(disp, &st);
	TEST_CHECK(st.sent_err_count == 3U && st.last_err == -ETIMEDOUT);
	TEST_EQ_STR(st.last_status, "API:ERR");
	TEST_EQ_INT(radio_arbiter_mode(), RADIO_LTE_RX);

	/* Verify arbiter balanced suspend/resume and concurrent UI/buzzer/RX loop never blocked */
	radio_arbiter_stats_t ast;
	radio_arbiter_get_stats(&ast);
	TEST_CHECK(ast.sdr_suspends == ast.sdr_resumes && ast.sdr_suspends == 4U);
	TEST_EQ_U32(ast.wifi_releases, ast.wifi_acquire_attempts);

	ticker.stop = true;
	pthread_join(tid, NULL);
	TEST_CHECK(ticker.ticks > 20U);
	TEST_CHECK(ticker.max_call_ms < 5);

	etws_dispatcher_stop(disp);
	etws_dispatcher_destroy(disp);
	buzzer_u132_mute();
	radio_arbiter_deinit();
	etws_clock_clear();
}

static void test_late_secondary_upgrade(mock_server_t *srv)
{
	mock_server_control(srv, "/__mock/mode", "{\"mode\":\"ok\"}");
	mock_server_control(srv, "/__mock/reset", NULL);

	etws_config_t cfg;
	etws_config_init_defaults(&cfg);
	TEST_EQ_U32(cfg.rule.start_min, 1080U);
	TEST_EQ_U32(cfg.rule.end_min, 480U);
	cfg.api_enabled = true;
	snprintf(cfg.api_url, sizeof(cfg.api_url), "http://127.0.0.1:%d/api/services/notify/test", srv->port);
	snprintf(cfg.payload_tpl, sizeof(cfg.payload_tpl), "{\"msg\":\"{{text}}\"}");
	cfg.timeout_ms = 2000;
	cfg.max_retries = 0;
	cfg.rule.enabled = true;
	cfg.rule.allow_earthquake = true;
	cfg.rule.allow_simulated = true;
	cfg.rule.time_window_enabled = false;
	cfg.rule.cooldown_sec = 60;
	etws_config_sanitize(&cfg);

	etws_clock_set_manual(jst_ms(23, 30));
	radio_arbiter_init(NULL);

	etws_dispatcher_t *disp = etws_dispatcher_create(&cfg, etws_transport_posix_default(), NULL, NULL);
	TEST_CHECK(disp != NULL);
	TEST_EQ_INT(etws_dispatcher_start(disp), 0);

	/* 1. Primary fires without secondary text */
	etws_alert_t pri = {
		.message_id = 0x1100,
		.serial_number = 0x7001,
		.category = ETWS_CAT_EARTHQUAKE,
		.has_primary = true,
		.has_secondary = false,
		.simulated = true,
		.rx_unix_ms = jst_ms(23, 30),
	};
	TEST_EQ_INT(etws_dispatcher_enqueue(disp, &pri, 0), 0);
	TEST_EQ_INT(etws_dispatcher_flush_wait(disp, 3000), 0);

	/* 2. Late secondary arrives within cooldown -> MUST bypass self-cooldown because tpl uses {{text}} */
	etws_alert_t sec = pri;
	sec.has_secondary = true;
	snprintf(sec.text_utf8, sizeof(sec.text_utf8), "遅延到達本文");
	TEST_EQ_INT(etws_dispatcher_enqueue(disp, &sec, 0), 0);
	TEST_EQ_INT(etws_dispatcher_flush_wait(disp, 3000), 0);

	/* 3. Unrelated 3rd alert during cooldown -> MUST be skipped */
	etws_alert_t third = sec;
	third.serial_number = 0x7002;
	TEST_EQ_INT(etws_dispatcher_enqueue(disp, &third, 0), 0);
	TEST_EQ_INT(etws_dispatcher_flush_wait(disp, 3000), 0);

	etws_dispatcher_stats_t st;
	etws_dispatcher_get_stats(disp, &st);
	TEST_EQ_U32(st.sent_ok_count, 2U);
	TEST_EQ_U32(st.skipped_count, 1U);
	TEST_EQ_INT(st.last_rule_decision, ETWS_RULE_SKIP_COOLDOWN);

	/* 4. When payload_tpl omits {{text}}, late secondary skips duplicate POST and keeps API:OK */
	snprintf(cfg.payload_tpl, sizeof(cfg.payload_tpl), "{\"entity_id\":\"light.living_room\"}");
	etws_dispatcher_update_config(disp, &cfg);
	pri.serial_number = 0x7010;
	sec.serial_number = 0x7010;
	TEST_EQ_INT(etws_dispatcher_enqueue(disp, &pri, 0), 0);
	TEST_EQ_INT(etws_dispatcher_flush_wait(disp, 3000), 0);
	TEST_EQ_INT(etws_dispatcher_enqueue(disp, &sec, 0), 0);
	TEST_EQ_INT(etws_dispatcher_flush_wait(disp, 3000), 0);

	etws_dispatcher_get_stats(disp, &st);
	TEST_EQ_U32(st.sent_ok_count, 2U); /* primary 0x7010 blocked by prior 60s cooldown from 0x7001 */
	TEST_EQ_STR(st.last_status, "API:SKIP");

	/* Reset cooldown by disabling cooldown temporarily to verify 0x7020 primary+secondary=1 POST & API:OK */
	cfg.rule.cooldown_sec = 0;
	etws_dispatcher_update_config(disp, &cfg);
	pri.serial_number = 0x7020;
	sec.serial_number = 0x7020;
	TEST_EQ_INT(etws_dispatcher_enqueue(disp, &pri, 0), 0);
	TEST_EQ_INT(etws_dispatcher_flush_wait(disp, 3000), 0);
	TEST_EQ_INT(etws_dispatcher_enqueue(disp, &sec, 0), 0);
	TEST_EQ_INT(etws_dispatcher_flush_wait(disp, 3000), 0);
	etws_dispatcher_get_stats(disp, &st);
	TEST_EQ_U32(st.sent_ok_count, 3U);
	TEST_EQ_STR(st.last_status, "API:OK");

	etws_dispatcher_stop(disp);
	etws_dispatcher_destroy(disp);
	radio_arbiter_deinit();
	etws_clock_clear();
}

typedef struct {
	int suspend_calls;
	int resume_calls;
	int wifi_conn_calls;
	int wifi_rel_calls;
	int fail_suspend_rc;
	int fail_wifi_rc;
} arb_fail_ctx_t;

static int fail_sdr_suspend(void *ctx)
{
	arb_fail_ctx_t *c = (arb_fail_ctx_t *)ctx;
	c->suspend_calls++;
	return c->fail_suspend_rc;
}

static int fail_sdr_resume(void *ctx)
{
	arb_fail_ctx_t *c = (arb_fail_ctx_t *)ctx;
	c->resume_calls++;
	return 0;
}

static int fail_wifi_conn(const char *s, const char *p, uint32_t t, void *ctx)
{
	(void)s; (void)p; (void)t;
	arb_fail_ctx_t *c = (arb_fail_ctx_t *)ctx;
	c->wifi_conn_calls++;
	return c->fail_wifi_rc;
}

static int fail_wifi_rel(void *ctx)
{
	arb_fail_ctx_t *c = (arb_fail_ctx_t *)ctx;
	c->wifi_rel_calls++;
	return 0;
}

static void *clear_lte_busy_thread(void *arg)
{
	uint32_t delay_ms = *(uint32_t *)arg;
	sleep_ms(delay_ms);
	radio_arbiter_lte_set_busy(false);
	return NULL;
}

static void test_radio_arbiter_rollbacks_and_lte_busy(void)
{
	/* 1. Rollback when sdr_suspend fails: wifi_connect never called, mode remains RADIO_LTE_RX */
	arb_fail_ctx_t ctx = {.fail_suspend_rc = -EIO, .fail_wifi_rc = 0};
	radio_arbiter_hal_t hal = {
		.wait_lte_idle = NULL,
		.sdr_suspend = fail_sdr_suspend,
		.sdr_resume = fail_sdr_resume,
		.wifi_connect = fail_wifi_conn,
		.wifi_release = fail_wifi_rel,
		.ctx = &ctx,
	};
	radio_arbiter_init(&hal);
	TEST_EQ_INT(radio_arbiter_acquire_wifi("ssid", "pass", 500), -EIO);
	TEST_EQ_INT(radio_arbiter_mode(), RADIO_LTE_RX);
	TEST_CHECK(radio_arbiter_is_lte_allowed());
	TEST_EQ_INT(ctx.suspend_calls, 1);
	TEST_EQ_INT(ctx.wifi_conn_calls, 0);
	TEST_EQ_INT(ctx.wifi_rel_calls, 0);
	TEST_EQ_INT(ctx.resume_calls, 0);
	radio_arbiter_stats_t ast;
	radio_arbiter_get_stats(&ast);
	TEST_EQ_U32(ast.wifi_acquire_attempts, 1U);
	TEST_EQ_U32(ast.wifi_acquire_fail, 1U);
	TEST_EQ_U32(ast.sdr_suspends, 0U);
	TEST_EQ_U32(ast.sdr_resumes, 0U);

	/* 2. Rollback when wifi_connect fails: wifi_release and sdr_resume both run, mode returns to RADIO_LTE_RX */
	memset(&ctx, 0, sizeof(ctx));
	ctx.fail_wifi_rc = -ETIMEDOUT;
	radio_arbiter_init(&hal);
	TEST_EQ_INT(radio_arbiter_acquire_wifi("ssid", "pass", 500), -ETIMEDOUT);
	TEST_EQ_INT(radio_arbiter_mode(), RADIO_LTE_RX);
	TEST_CHECK(radio_arbiter_is_lte_allowed());
	TEST_EQ_INT(ctx.suspend_calls, 1);
	TEST_EQ_INT(ctx.wifi_conn_calls, 1);
	TEST_EQ_INT(ctx.wifi_rel_calls, 1);
	TEST_EQ_INT(ctx.resume_calls, 1);
	radio_arbiter_get_stats(&ast);
	TEST_EQ_U32(ast.wifi_acquire_fail, 1U);
	TEST_EQ_U32(ast.sdr_suspends, 1U);
	TEST_EQ_U32(ast.sdr_resumes, 1U);
	TEST_EQ_U32(ast.wifi_releases, 1U);

	/* 3. lte_busy wait & timeout behavior using default_wait_lte_idle (200 ms timeout) */
	memset(&ctx, 0, sizeof(ctx));
	radio_arbiter_init(&hal);
	radio_arbiter_lte_set_busy(true);
	int64_t t0 = mono_ms();
	TEST_EQ_INT(radio_arbiter_acquire_wifi("ssid", "pass", 500), 0);
	int64_t dt_timeout = mono_ms() - t0;
	TEST_CHECK(dt_timeout >= 180); /* waited out ~200 ms LTE_IDLE_WAIT_MS */
	TEST_EQ_INT(radio_arbiter_release_wifi(), 0);
	radio_arbiter_lte_set_busy(false);

	/* lte_busy cleared by background thread after 35 ms -> acquire proceeds promptly */
	radio_arbiter_lte_set_busy(true);
	uint32_t clr_ms = 35;
	pthread_t tid;
	TEST_EQ_INT(pthread_create(&tid, NULL, clear_lte_busy_thread, &clr_ms), 0);
	int64_t t1 = mono_ms();
	TEST_EQ_INT(radio_arbiter_acquire_wifi("ssid", "pass", 500), 0);
	int64_t dt_wait = mono_ms() - t1;
	pthread_join(tid, NULL);
	TEST_CHECK(dt_wait >= 25 && dt_wait < 180);
	TEST_EQ_INT(radio_arbiter_release_wifi(), 0);
	radio_arbiter_deinit();
}

static void test_dispatcher_retries_overflow_and_bypass(mock_server_t *srv)
{
	etws_config_t cfg;
	etws_config_init_defaults(&cfg);
	cfg.api_enabled = true;
	snprintf(cfg.api_url, sizeof(cfg.api_url), "http://127.0.0.1:%d/api/services/notify/test", srv->port);
	snprintf(cfg.payload_tpl, sizeof(cfg.payload_tpl), "{\"id\":\"{{msg_id}}\"}");
	cfg.timeout_ms = 1000;
	cfg.max_retries = 2; /* 1 initial + 2 retries = 3 attempts */
	cfg.rule.enabled = true;
	cfg.rule.time_window_enabled = false;
	cfg.rule.cooldown_sec = 0;
	etws_config_sanitize(&cfg);

	mock_arbiter_ctx_t actx = {0};
	radio_arbiter_hal_t ahal = {
		.wait_lte_idle = arb_wait_idle,
		.sdr_suspend = arb_sdr_suspend,
		.sdr_resume = arb_sdr_resume,
		.wifi_connect = arb_wifi_conn,
		.wifi_release = arb_wifi_rel,
		.ctx = &actx,
	};
	radio_arbiter_init(&ahal);
	etws_clock_set_manual(jst_ms(23, 30));

	/* 1. max_retries=2 executes 3 attempts with balanced Wi-Fi acquire/release per attempt */
	mock_server_control(srv, "/__mock/mode", "{\"mode\":\"error500\"}");
	etws_dispatcher_t *disp = etws_dispatcher_create(&cfg, etws_transport_posix_default(), NULL, NULL);
	TEST_CHECK(disp != NULL);
	TEST_EQ_INT(etws_dispatcher_start(disp), 0);

	etws_alert_t alert = {
		.message_id = 0x1100,
		.serial_number = 0x7100,
		.category = ETWS_CAT_EARTHQUAKE,
		.has_primary = true,
		.simulated = true,
		.rx_unix_ms = jst_ms(23, 30),
	};
	TEST_EQ_INT(etws_dispatcher_enqueue(disp, &alert, 0), 0);
	TEST_EQ_INT(etws_dispatcher_flush_wait(disp, 5000), 0);

	etws_dispatcher_stats_t st;
	etws_dispatcher_get_stats(disp, &st);
	TEST_EQ_U32(st.sent_err_count, 1U);
	TEST_EQ_INT(st.last_http_status, 500);
	TEST_EQ_STR(st.last_status, "API:ERR");
	TEST_EQ_INT(actx.suspend_calls, 3);
	TEST_EQ_INT(actx.resume_calls, 3);
	TEST_EQ_INT(actx.wifi_conn_calls, 3);
	TEST_EQ_INT(actx.wifi_rel_calls, 3);
	TEST_EQ_INT(radio_arbiter_mode(), RADIO_LTE_RX);

	/* 2. enqueue_bypass_rules delivers even when api_enabled=false & outside time window */
	mock_server_control(srv, "/__mock/mode", "{\"mode\":\"ok\"}");
	cfg.api_enabled = false;
	cfg.rule.time_window_enabled = true;
	cfg.rule.start_min = 22 * 60;
	cfg.rule.end_min = 6 * 60;
	etws_dispatcher_update_config(disp, &cfg);
	etws_clock_set_manual(jst_ms(12, 0)); /* daytime: normal enqueue would SKIP */

	TEST_EQ_INT(etws_dispatcher_enqueue(disp, &alert, 0), 0);
	TEST_EQ_INT(etws_dispatcher_flush_wait(disp, 3000), 0);
	etws_dispatcher_get_stats(disp, &st);
	TEST_EQ_U32(st.skipped_count, 1U);
	TEST_EQ_U32(st.sent_ok_count, 0U);

	TEST_EQ_INT(etws_dispatcher_enqueue_bypass_rules(disp, &alert), 0);
	TEST_EQ_INT(etws_dispatcher_flush_wait(disp, 3000), 0);
	etws_dispatcher_get_stats(disp, &st);
	TEST_EQ_U32(st.sent_ok_count, 1U);
	TEST_EQ_STR(st.last_status, "API:OK");

	etws_dispatcher_stop(disp);
	etws_dispatcher_destroy(disp);

	/* 3. Queue overflow & etws_dispatcher_get_config() & flush_wait() -ETIMEDOUT */
	cfg.api_enabled = true;
	cfg.rule.time_window_enabled = false;
	etws_dispatcher_t *qdisp = etws_dispatcher_create(&cfg, etws_transport_posix_default(), NULL, NULL);
	TEST_CHECK(qdisp != NULL);

	etws_config_t got_cfg;
	memset(&got_cfg, 0, sizeof(got_cfg));
	etws_dispatcher_get_config(qdisp, &got_cfg);
	TEST_CHECK(got_cfg.api_enabled);
	TEST_EQ_STR(got_cfg.api_url, cfg.api_url);

	for (uint32_t i = 0; i < ETWS_DISPATCH_QUEUE_CAP; i++) {
		alert.serial_number = (uint16_t)(0x7200U + i);
		TEST_EQ_INT(etws_dispatcher_enqueue(qdisp, &alert, 5000U), 0);
	}
	alert.serial_number = 0x72FFU;
	TEST_EQ_INT(etws_dispatcher_enqueue(qdisp, &alert, 5000U), -ENOSPC);
	etws_dispatcher_get_stats(qdisp, &st);
	TEST_EQ_U32(st.enqueued_count, ETWS_DISPATCH_QUEUE_CAP);
	TEST_EQ_U32(st.dropped_count, 1U);

	/* Worker not started (items queued for 5000 ms) -> flush_wait(20) returns -ETIMEDOUT */
	TEST_EQ_INT(etws_dispatcher_flush_wait(qdisp, 20U), -ETIMEDOUT);

	etws_dispatcher_destroy(qdisp);
	radio_arbiter_deinit();
	etws_clock_clear();
}

int main(void)
{
	test_rule_engine();
	test_secret_redaction_and_json_escape();
	test_radio_arbiter_rollbacks_and_lte_busy();

	mock_server_t srv;
	mock_server_start(&srv);
	test_ha_api_and_fault_isolation(&srv);
	test_late_secondary_upgrade(&srv);
	test_dispatcher_retries_overflow_and_bypass(&srv);
	mock_server_stop(&srv);

	puts("ETWS Home Assistant API, rule engine, late secondary, secret redaction, and fault isolation checks passed");
	return 0;
}
