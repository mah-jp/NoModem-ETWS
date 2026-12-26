/* SPDX-License-Identifier: AGPL-3.0-or-later */
/*
 * End-to-end host integration test:
 *   etws_sim_inject (real UPER) -> etws_engine_t -> oled_meter + buzzer_u132 + etws_dispatcher
 *   -> mock_ha_server.py -> API:OK OLED status -> etws_button short press ack/mute -> normal meter
 */
#ifndef _POSIX_C_SOURCE
#define _POSIX_C_SOURCE 200809L
#endif

#include <fcntl.h>
#include <signal.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

#include "buzzer_u132.h"
#include "etws_api.h"
#include "etws_button.h"
#include "etws_config.h"
#include "etws_decode.h"
#include "etws_dispatcher.h"
#include "etws_rx.h"
#include "etws_sim.h"
#include "oled_meter.h"
#include "radio_arbiter.h"
#include "test_assert.h"

const etws_http_transport_t *etws_transport_posix_default(void);

#ifndef MOCK_HA_SERVER_PATH
#define MOCK_HA_SERVER_PATH "apps/cell_scan/tests/mock_ha_server.py"
#endif

static void sleep_ms(uint32_t ms)
{
	struct timespec ts = {
		.tv_sec = (time_t)(ms / 1000U),
		.tv_nsec = (long)((ms % 1000U) * 1000000U),
	};
	nanosleep(&ts, NULL);
}

static int64_t mono_ms(void)
{
	struct timespec ts;
	TEST_CHECK(clock_gettime(CLOCK_MONOTONIC, &ts) == 0);
	return (int64_t)ts.tv_sec * 1000 + (int64_t)(ts.tv_nsec / 1000000L);
}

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

typedef struct {
	bool last_is_stop;
	uint32_t last_freq;
	int pwm_on_count;
	int stop_count;
} buzzer_probe_t;

static void probe_pwm_set(uint32_t freq_hz, uint32_t duty_permille, void *ctx)
{
	buzzer_probe_t *p = (buzzer_probe_t *)ctx;
	p->last_is_stop = false;
	p->last_freq = freq_hz;
	if (duty_permille > 0U) p->pwm_on_count++;
}

static void probe_pwm_stop(void *ctx)
{
	buzzer_probe_t *p = (buzzer_probe_t *)ctx;
	p->last_is_stop = true;
	p->stop_count++;
}

typedef struct {
	etws_dispatcher_t *disp;
	int primary_fired;
	int secondary_fired;
} app_wire_t;

static void wire_on_primary(const etws_alert_t *alert, void *user)
{
	app_wire_t *w = (app_wire_t *)user;
	w->primary_fired++;
	oled_meter_etws_alert(alert, false, "API:WAIT");
	buzzer_u132_trigger(alert->category, alert->is_test);
	TEST_EQ_INT(etws_dispatcher_enqueue(w->disp, alert,
					    alert->has_secondary ? 0U : ETWS_SIB10_GRACE_MS), 0);
}

static void wire_on_secondary(const etws_alert_t *alert, void *user)
{
	app_wire_t *w = (app_wire_t *)user;
	w->secondary_fired++;
	oled_meter_etws_alert(alert, !buzzer_u132_is_active(), NULL);
	int rc = etws_dispatcher_notify_secondary(w->disp, alert);
	if (rc <= 0) {
		TEST_EQ_INT(etws_dispatcher_enqueue(w->disp, alert, 0), 0);
	}
}

static void wire_api_status(const char *status, void *user)
{
	(void)user;
	oled_meter_etws_update_api_status(status);
}

int main(void)
{
	/* 1. Start local mock Home Assistant HTTP server */
	char tmp_dir[] = "/tmp/nomodem_int_XXXXXX";
	TEST_CHECK(mkdtemp(tmp_dir) != NULL);
	char ready_file[192], log_file[192], script[256];
	snprintf(ready_file, sizeof(ready_file), "%s/port.txt", tmp_dir);
	snprintf(log_file, sizeof(log_file), "%s/requests.json", tmp_dir);
	resolve_server_script(script, sizeof(script));

	pid_t pid = fork();
	TEST_CHECK(pid >= 0);
	if (pid == 0) {
		int devnull = open("/dev/null", O_RDWR);
		if (devnull >= 0) {
			(void)dup2(devnull, STDIN_FILENO);
			(void)dup2(devnull, STDOUT_FILENO);
			(void)dup2(devnull, STDERR_FILENO);
			if (devnull > STDERR_FILENO) close(devnull);
		}
		char *argv[] = {
			"python3", script, "--host", "127.0.0.1", "--port", "0",
			"--ready-file", ready_file, "--log-file", log_file, NULL,
		};
		execvp("python3", argv);
		_exit(127);
	}

	int port = 0;
	int64_t deadline = mono_ms() + 4000;
	while (mono_ms() < deadline) {
		FILE *f = fopen(ready_file, "r");
		if (f) {
			if (fscanf(f, "%d", &port) == 1 && port > 0) {
				fclose(f);
				break;
			}
			fclose(f);
		}
		sleep_ms(10);
	}
	TEST_CHECK(port > 0);

	/* 2. Wire subsystems together */
	radio_arbiter_init(NULL);
	oled_meter_init_host();
	oled_meter_lock_reset(2550600);
	oled_meter_lock_update(2550600, 10, -80.0f, 15.0f, 0.0f, 0, true);
	TEST_CHECK(!oled_meter_is_alert_active());

	buzzer_probe_t bprobe = {0};
	buzzer_hal_t bhal = {.pwm_set = probe_pwm_set, .pwm_stop_low = probe_pwm_stop, .ctx = &bprobe};
	buzzer_u132_init(&bhal, 30);

	/* 23:45 JST (inside 22:00..06:00 night window) */
	const int64_t jst_2345_ms = (INT64_C(1798070400) - 9 * 3600 + 23 * 3600 + 45 * 60) * 1000;
	etws_clock_set_manual(jst_2345_ms);

	etws_config_t cfg;
	etws_config_init_defaults(&cfg);
	cfg.api_enabled = true;
	snprintf(cfg.api_url, sizeof(cfg.api_url), "http://127.0.0.1:%d/api/services/light/turn_on", port);
	snprintf(cfg.api_bearer, sizeof(cfg.api_bearer), "integration-token-xyz");
	snprintf(cfg.payload_tpl, sizeof(cfg.payload_tpl),
		 "{\"entity_id\":\"light.living_room\",\"message\":\"{{text}}\"}");
	cfg.rule.enabled = true;
	cfg.rule.allow_earthquake = true;
	cfg.rule.allow_simulated = true;
	cfg.rule.time_window_enabled = true;
	cfg.rule.start_min = 22 * 60;
	cfg.rule.end_min = 6 * 60;
	cfg.rule.tz_offset_min = 540;
	etws_config_sanitize(&cfg);

	etws_dispatcher_t *disp = etws_dispatcher_create(
		&cfg, etws_transport_posix_default(), wire_api_status, NULL);
	TEST_CHECK(disp != NULL);
	TEST_EQ_INT(etws_dispatcher_start(disp), 0);

	app_wire_t wire = {.disp = disp};
	etws_engine_t eng;
	etws_engine_init(&eng, wire_on_primary, wire_on_secondary, &wire);

	/* 3. Inject simulated ETWS earthquake (UPER Paging + SIB10 + SIB11) */
	TEST_CHECK(etws_sim_inject(ETWS_SIM_EARTHQUAKE, &eng, mono_ms(), etws_clock_now_unix_ms()) >= 2);
	TEST_CHECK(wire.primary_fired == 1 && wire.secondary_fired == 1);
	TEST_CHECK(oled_meter_is_alert_active());
	TEST_CHECK(buzzer_u132_is_active());
	TEST_CHECK(bprobe.pwm_on_count >= 1 && bprobe.last_freq == 880U);

	uint8_t fb_alert[64][16], fb_api_ok[64][16], fb_normal[64][16];
	oled_meter_get_fb(fb_alert);

	/* 4. Wait for dispatcher to complete HA request (grace delay cancelled immediately by SIB11) */
	TEST_EQ_INT(etws_dispatcher_flush_wait(disp, 3000), 0);
	etws_dispatcher_stats_t dst;
	etws_dispatcher_get_stats(disp, &dst);
	TEST_CHECK(dst.sent_ok_count == 1U && dst.sent_err_count == 0U);
	TEST_EQ_U32(dst.skipped_count, 0U);
	TEST_EQ_U32(dst.secondary_updated_count, 1U);
	TEST_EQ_STR(dst.last_status, "API:OK");
	TEST_EQ_INT(radio_arbiter_mode(), RADIO_LTE_RX);

	oled_meter_get_fb(fb_api_ok);
	TEST_CHECK(memcmp(fb_api_ok, fb_alert, sizeof(fb_alert)) != 0);

	/* Verify mock_ha_server logged a single valid JSON POST with Bearer auth + full text */
	char log_buf[8192];
	FILE *lf = fopen(log_file, "r");
	TEST_CHECK(lf != NULL);
	size_t ln = fread(log_buf, 1, sizeof(log_buf) - 1U, lf);
	log_buf[ln] = '\0';
	fclose(lf);
	TEST_CONTAINS(log_buf, "\"index\": 0");
	TEST_CHECK(strstr(log_buf, "\"index\": 1") == NULL);
	TEST_CONTAINS(log_buf, "\"method\": \"POST\"");
	TEST_CONTAINS(log_buf, "\"path\": \"/api/services/light/turn_on\"");
	TEST_CONTAINS(log_buf, "\"authorization\": \"Bearer integration-token-xyz\"");
	TEST_CONTAINS(log_buf, "\"json_valid\": true");
	TEST_CONTAINS(log_buf, "緊急地震速報");

	/* 5. Short press BOOT button -> mute buzzer + clear OLED alert -> normal meter restored */
	etws_button_t btn;
	etws_button_init(&btn);
	TEST_EQ_INT(etws_button_poll(&btn, true, 100), ETWS_BTN_NONE);
	TEST_EQ_INT(etws_button_poll(&btn, true, 150), ETWS_BTN_NONE);
	TEST_EQ_INT(etws_button_poll(&btn, false, 300), ETWS_BTN_NONE);
	TEST_EQ_INT(etws_button_poll(&btn, false, 350), ETWS_BTN_SHORT);

	buzzer_u132_mute();
	oled_meter_etws_clear();
	TEST_CHECK(!buzzer_u132_is_active());
	TEST_CHECK(bprobe.last_is_stop);
	TEST_CHECK(!oled_meter_is_alert_active());

	oled_meter_lock_update(2550600, 10, -79.0f, 16.0f, 5.0f, 0, true);
	oled_meter_get_fb(fb_normal);
	TEST_CHECK(memcmp(fb_normal, fb_api_ok, sizeof(fb_normal)) != 0);

	/* 6. Cleanup */
	etws_dispatcher_stop(disp);
	etws_dispatcher_destroy(disp);
	radio_arbiter_deinit();
	etws_clock_clear();

	(void)kill(pid, SIGTERM);
	int wst = 0;
	(void)waitpid(pid, &wst, 0);
	unlink(ready_file);
	unlink(log_file);
	rmdir(tmp_dir);

	puts("ETWS end-to-end integration test passed");
	return 0;
}
