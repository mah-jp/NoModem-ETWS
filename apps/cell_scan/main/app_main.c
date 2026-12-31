/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Modified by Masahiko Ohkubo (mah-jp) on 2026-12-23: integrated SH1107 OLED dynamic LTE meter and boot auto-lock. */
/* Modified by Masahiko Ohkubo (mah-jp) on 2026-12-24: integrated ETWS disaster alert monitor, M5STACK-U132 buzzer,
 * BOOT button, simulated triggers, radio arbiter, NVS config, Home Assistant / Web API dispatcher, and CLI commands. */
/* Modified by Masahiko Ohkubo (mah-jp) on 2026-12-25: added dedicated UART NDJSON bridge output on D6 (GPIO43)
 * for 2-chip split operation with M5Stack ATOM Lite (Wi-Fi/HA), explicit 2-chip status/CLI guidance,
 * strict CLI range validation, concrete error reasons, manual lock drift-window parity, OLED TZ/shell sync,
 * and Japanese LTE autoscan + fixed-frequency lock mode integration (NVS prefs, throttled OLED progress,
 * boot button cancel guard, and CLI commands). */
/* cell_scan: receive only. Lists the LTE cells the board hears (scan.c) and measures the board's crystal against
 * them; console commands on the "scan" task (core 1). */
#include <ctype.h>
#include <errno.h>
#include <inttypes.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "sdkconfig.h"
#include "esp_heap_caps.h"
#include "esp_idf_version.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "nvs_flash.h"

#include <esp_sdr/esp_sdr.h>

#include "autoscan.h"
#include "board_xtal.h"
#include "buzzer_u132.h"
#include "cell_scan_cli.h"
#include "etws_api.h"
#include "etws_button.h"
#include "etws_config.h"
#include "etws_decode.h"
#include "etws_dispatcher.h"
#include "etws_rule.h"
#include "etws_rx.h"
#include "etws_sim.h"
#include "etws_uart.h"
#include "lab_shell.h"
#include "lte_phy_internal.h"
#include "oled_meter.h"
#include "radio_arbiter.h"
#include "scan.h"
#include "sdr_os.h"

#define SCAN_CORE 1
#define P sdr_console_printf

#ifndef CONFIG_ETWS_UART_ENABLE
#define CONFIG_ETWS_UART_ENABLE 1
#endif
#ifndef CONFIG_ETWS_UART_TX_GPIO
#define CONFIG_ETWS_UART_TX_GPIO ETWS_UART_DEFAULT_TX_GPIO
#endif
#ifndef CONFIG_ETWS_UART_BAUD
#define CONFIG_ETWS_UART_BAUD ((int)ETWS_UART_DEFAULT_BAUD)
#endif
#ifndef CONFIG_ETWS_SCAN_BEEP_ENABLE
#define CONFIG_ETWS_SCAN_BEEP_ENABLE 1
#endif
#ifndef CONFIG_ETWS_REMOTE_ACK_GPIO
#define CONFIG_ETWS_REMOTE_ACK_GPIO 44
#endif

static const char build_stamp[] = LTE_BUILD_STAMP;
static struct cell g_cells[SCAN_CELLS_MAX];
static int g_n = -1;		/* cells of the last scan, -1: none yet */
static bool g_time_valid;
static struct scan_time_reading g_time;
static bool g_stored;		/* the crystal value came from NVS */
static int g_start_rc = -1;	/* scan_task's start: 0 once the radio and the scan buffers are up */

static etws_config_t g_etws_cfg;
static etws_lock_prefs_t g_lock_prefs;
static SDR_MUTEX_DEFINE(g_etws_cfg_lock);
static SDR_MUTEX_DEFINE(g_etws_eng_lock);
static SDR_MUTEX_DEFINE(g_etws_btn_lock);
static bool g_boot_cancel_guard;
static bool g_boot_cancel_requested;
static etws_rx_ctx_t *g_etws_rx;
static etws_dispatcher_t *g_etws_disp;
static etws_button_t g_etws_btn;
#if CONFIG_ETWS_REMOTE_ACK_GPIO >= 0
static etws_remote_ack_t g_remote_ack_st;
static esp_timer_handle_t g_remote_ack_timer;
static sdr_atomic_t g_remote_ack_pending;
#endif
static sdr_atomic_t g_atom_probe_flag;
static sdr_atomic_t g_boot_cancel_flag;
static int g_atom_link_status; /* -1: NO_REPLY, 0: UNKNOWN, 1: OK */

/* FDD and TDD bands the radio reaches (1840-2780 MHz), as kHz ranges. */
static const int32_t all_ranges[][2] = {
	{1840000, 2025000}, {2110000, 2200000}, {2300000, 2400000}, {2483500, 2495000}, {2496000, 2690000},
};

/* After a scan: the crystal measured again on the strongest cell; stored for the crystal's temperature.
 * Flash is written here, with the radio idle. */
static void calibrate(void)
{
	int32_t ppb;
	int which;
	if (scan_xtal_measure(g_cells, g_n, &ppb, &which) != 0) return;
	if (labs(ppb) > SCAN_XTAL_MAX_PPB) {
		P("crystal: %ld ppb is beyond +-%d ppm: not used (check the board, or scan with `ppb` set near it)\n",
		  (long)ppb, SCAN_XTAL_MAX_PPB / 1000);
		return;
	}
	g_stored = board_xtal_store(ppb) == 0; /* a point of its curve over the temperature */
	P("crystal: %ld ppb (cell at %ld.%ld MHz, PCI %d)%s\n", (long)ppb, (long)(g_cells[which].khz / 1000),
	  (long)(g_cells[which].khz % 1000 / 100), g_cells[which].pci, g_stored ? ", stored" : ", NOT stored (NVS error)");
	(void)esp_sdr_set_freq_corr_ppb(ppb);
}

static bool probe_atom_link(void);

static void play_scan_cue(buzzer_cue_t cue)
{
#if CONFIG_ETWS_SCAN_BEEP_ENABLE
	if (buzzer_u132_play_cue(cue) == 0) {
		/* Let the short 1-shot cue finish and drive buzzer GPIO LOW before RF capture. */
		for (int i = 0; i < 15 && buzzer_u132_is_active(); i++) {
			sdr_sleep_ms(20);
		}
	}
#else
	(void)cue;
#endif
}

/* scan | scan <band> | scan <from MHz> <to MHz> */
static void cmd_scan(char **w, int n)
{
	int32_t r[1][2];
	const int32_t (*ranges)[2] = all_ranges;
	int count = sizeof(all_ranges) / sizeof(all_ranges[0]);
	if (n == 3) {
		if (!cell_scan_parse_mhz_khz(w[1], &r[0][0]) || !cell_scan_parse_mhz_khz(w[2], &r[0][1])) {
			P("scan: invalid frequency range (expected 1840.0..2780.0 MHz)\n");
			return;
		}
		if (r[0][0] > r[0][1]) {
			P("scan: start frequency must be <= end frequency\n");
			return;
		}
		ranges = (const int32_t (*)[2])r, count = 1;
	} else if (n == 2) {
		long band = 0;
		if (!cell_scan_parse_int_range(w[1], 1, 88, &band) || !scan_band_range((int)band, r[0])) {
			P("scan: band '%s' is outside the supported downlink ranges (1..88)\n", w[1]);
			return;
		}
		ranges = (const int32_t (*)[2])r, count = 1;
	} else if (n != 1) {
		P("%s\n", cell_scan_cli_usage_for_cmd("scan"));
		return;
	}
	play_scan_cue(BUZZER_CUE_SCAN_START);
	(void)probe_atom_link();
	g_n = scan_run(ranges, count, g_stored ? 3 : CS_SHIFTS_WIDE, g_cells, SCAN_CELLS_MAX);
	scan_print(g_cells, g_n);
	calibrate();
	play_scan_cue(BUZZER_CUE_SCAN_DONE);
}

static bool time_scan_args(char **w, int n)
{
	if (n == 2) {
		long band = 0;
		int32_t r[2];
		return cell_scan_parse_int_range(w[1], 1, 88, &band) && scan_band_range((int)band, r);
	}
	if (n != 3) return false;
	int32_t first = 0, last = 0;
	return cell_scan_parse_mhz_khz(w[1], &first) &&
	       cell_scan_parse_mhz_khz(w[2], &last) &&
	       first <= last;
}

static void cmd_timescan(char **w, int n)
{
	if (!time_scan_args(w, n)) {
		P("%s\n", cell_scan_cli_usage_for_cmd("timescan"));
		return;
	}
	scan_time_begin(esp_timer_get_time() + INT64_C(120000000));
	cmd_scan(w, n);
	if (scan_time_finish(&g_time)) {
		g_time_valid = true;
		int64_t elapsed_ms = (esp_timer_get_time() - g_time.monotonic_us) / 1000;
		etws_clock_set_sib16(g_time.unix_ms + elapsed_ms);
		P("timescan: UTC anchor at %ld.%ld MHz PCI %u\n", (long)(g_time.frequency_khz / 1000),
		  (long)(g_time.frequency_khz % 1000 / 100), (unsigned)g_time.physical_cell_id);
	} else {
		P("timescan: no consistent SIB16 UTC received\n");
	}
}

static void cmd_time(void)
{
	if (!g_time_valid) {
		P("time: no SIB16 anchor; run timescan <band | from MHz to MHz>\n");
		return;
	}
	int64_t elapsed_ms = (esp_timer_get_time() - g_time.monotonic_us) / 1000;
	P("time: unix_ms=%" PRId64 " anchor_unix_ms=%" PRId64 " elapsed_ms=%" PRId64 " (SIB16)\n",
	  g_time.unix_ms + elapsed_ms, g_time.unix_ms, elapsed_ms);
}

/* xtal: the stored crystal value; xtal set <ppb>: store by hand; xtal clear: forget it (the next scan measures again). */
static void cmd_xtal(char **w, int n)
{
	int32_t ppb;
	if (n == 2 && !strcmp(w[1], "clear")) {
		g_stored = false;
		(void)esp_sdr_set_freq_corr_ppb(0); /* a wrong value typed by hand must not spoil the next scan */
		int xrc = board_xtal_clear();
		if (xrc == 0) P("xtal: cleared; the next scan measures it again\n");
		else P("xtal: board_xtal_clear failed (%d: %s)\n", xrc, etws_strerror(xrc));
	} else if (n == 3 && !strcmp(w[1], "set")) {
		long v = 0;
		if (!cell_scan_parse_int_range(w[2], -ESP_SDR_FREQ_CORR_MAX_PPB, ESP_SDR_FREQ_CORR_MAX_PPB, &v)) {
			P("xtal: give a whole number within +-%d ppb\n", ESP_SDR_FREQ_CORR_MAX_PPB);
		} else if (board_xtal_store((int32_t)v) != 0) {
			P("xtal: NOT stored (NVS error)\n");
		} else {
			g_stored = true;
			(void)esp_sdr_set_freq_corr_ppb((int32_t)v);
			P("xtal: %ld ppb (stored)\n", v);
		}
	} else if (n == 1) {
		if (board_xtal_load(&ppb) == 0) {
			P("xtal: %ld ppb (stored)\n", (long)ppb);
		} else {
			P("xtal: nothing stored yet; a scan that finds a cell measures it\n");
		}
	} else {
		P("%s\n", cell_scan_cli_usage_for_cmd("xtal"));
	}
}

#ifdef CONFIG_ETWS_STANDALONE_WIFI
static void oled_status_cb(const char *status, void *user)
{
	(void)user;
	if (status && strcmp(status, "API:OFF") == 0 && etws_uart_is_ready()) {
		oled_meter_etws_update_api_status("UART:TX");
		return;
	}
	oled_meter_etws_update_api_status(status);
}
#endif

static void on_etws_primary(const etws_alert_t *alert, void *user)
{
	(void)user;
	if (!alert) return;
	errno = 0;
	int uart_rc = etws_uart_send_alert(alert, "primary");
	const char *init_api = (!g_etws_disp)
				       ? (uart_rc == 0 ? "UART:TX"
							: (etws_uart_is_ready() ? "UART:ERR" : "UART:OFF"))
				       : (alert->has_secondary ? "API:WAIT" : "API:GRACE");
	oled_meter_etws_alert(alert, false, init_api);
	buzzer_u132_trigger(alert->category, alert->is_test);
	if (uart_rc != 0) {
		P("etws: etws_uart_send_alert(primary) failed: %d (%s, errno=%d)\n",
		  uart_rc, etws_strerror(uart_rc), errno);
	}
	if (g_etws_disp) {
		uint32_t delay = alert->has_secondary ? 0U : (uint32_t)ETWS_SIB10_GRACE_MS;
		int drc = etws_dispatcher_enqueue(g_etws_disp, alert, delay);
		if (drc != 0) {
			P("etws: etws_dispatcher_enqueue(primary) failed: %d (%s)\n",
			  drc, etws_strerror(drc));
		}
	}
	P("ETWS PRIMARY: cat=%s id=0x%04X sn=0x%04X test=%d sim=%d\n",
	  etws_category_name(alert->category), (unsigned)alert->message_id,
	  (unsigned)alert->serial_number, alert->is_test ? 1 : 0, alert->simulated ? 1 : 0);
}

static void on_etws_secondary(const etws_alert_t *alert, void *user)
{
	(void)user;
	if (!alert) return;
	errno = 0;
	int uart_rc = etws_uart_send_alert(alert, "secondary");
	const char *uart_status = NULL;
	if (!g_etws_disp) {
		uart_status = (uart_rc == 0) ? "UART:TX"
					     : (etws_uart_is_ready() ? "UART:ERR" : "UART:OFF");
	}
	oled_meter_etws_alert(alert, !buzzer_u132_is_active(), uart_status);
	if (uart_rc != 0) {
		P("etws: etws_uart_send_alert(secondary) failed: %d (%s, errno=%d)\n",
		  uart_rc, etws_strerror(uart_rc), errno);
	}
	if (g_etws_disp) {
		int nrc = etws_dispatcher_notify_secondary(g_etws_disp, alert);
		if (nrc == 0) {
			int drc = etws_dispatcher_enqueue(g_etws_disp, alert, 0U);
			if (drc != 0) {
				P("etws: etws_dispatcher_enqueue(secondary) failed: %d (%s)\n",
				  drc, etws_strerror(drc));
			}
		}
	}
	P("ETWS SECONDARY: cat=%s id=0x%04X sn=0x%04X text=%s\n",
	  etws_category_name(alert->category), (unsigned)alert->message_id,
	  (unsigned)alert->serial_number, alert->text_utf8);
	char *esc_text = malloc(ETWS_TEXT_MAX * 2U);
	if (esc_text) {
		if (etws_json_escape_string(alert->text_utf8, esc_text, ETWS_TEXT_MAX * 2U) < 0) {
			esc_text[0] = '\0';
		}
		P("JSON {\"etws\":true,\"category\":\"%s\",\"msg_id\":\"0x%04X\",\"serial\":\"0x%04X\","
		  "\"test\":%s,\"simulated\":%s,\"text\":\"%s\"}\n",
		  etws_category_name(alert->category), (unsigned)alert->message_id,
		  (unsigned)alert->serial_number,
		  alert->is_test ? "true" : "false",
		  alert->simulated ? "true" : "false",
		  esc_text);
		free(esc_text);
	}
}

etws_rx_ctx_t *cell_scan_etws_rx_ctx(void);
void cell_scan_poll_button(void);

etws_rx_ctx_t *cell_scan_etws_rx_ctx(void)
{
	return g_etws_rx;
}

#if CONFIG_ETWS_REMOTE_ACK_GPIO >= 0
static void remote_ack_timer_cb(void *arg)
{
	(void)arg;
	bool r_low = etws_button_read_gpio(CONFIG_ETWS_REMOTE_ACK_GPIO);
	bool suppressed = (sdr_atomic_get(&g_atom_probe_flag) != 0) ||
			  (sdr_atomic_get(&g_boot_cancel_flag) != 0);
	if (etws_remote_ack_step(&g_remote_ack_st, r_low, suppressed)) {
		buzzer_u132_mute();
		(void)sdr_atomic_set(&g_remote_ack_pending, 1);
	}
}
#endif

void cell_scan_poll_button(void)
{
	sdr_mutex_lock(&g_etws_btn_lock);
	bool pressed = etws_button_read_gpio(CONFIG_ETWS_BUTTON_GPIO);
	int64_t now_ms = esp_timer_get_time() / 1000;
	bool was_stable_pressed = g_etws_btn.initialized && g_etws_btn.stable_pressed;
	etws_button_event_t ev = etws_button_poll(&g_etws_btn, pressed, now_ms);
#if CONFIG_ETWS_REMOTE_ACK_GPIO >= 0
	if (!g_remote_ack_timer) {
		bool r_low = etws_button_read_gpio(CONFIG_ETWS_REMOTE_ACK_GPIO);
		bool suppressed = (sdr_atomic_get(&g_atom_probe_flag) != 0) ||
				  (sdr_atomic_get(&g_boot_cancel_flag) != 0);
		if (etws_remote_ack_step(&g_remote_ack_st, r_low, suppressed)) {
			buzzer_u132_mute();
			(void)sdr_atomic_set(&g_remote_ack_pending, 1);
		}
	}
#endif
	if (g_boot_cancel_guard) {
		if (ev == ETWS_BTN_SHORT || ev == ETWS_BTN_LONG ||
		    (!was_stable_pressed && g_etws_btn.stable_pressed)) {
			g_boot_cancel_requested = true;
		}
		sdr_mutex_unlock(&g_etws_btn_lock);
		return;
	}
	sdr_mutex_unlock(&g_etws_btn_lock);
#if CONFIG_ETWS_REMOTE_ACK_GPIO >= 0
	if (sdr_atomic_set(&g_remote_ack_pending, 0) != 0) {
		buzzer_u132_mute();
		oled_meter_etws_clear();
		P("etws: remote ACK (GPIO%d) -> buzzer muted, OLED cleared\n",
		  CONFIG_ETWS_REMOTE_ACK_GPIO);
	}
#endif
	if (ev == ETWS_BTN_SHORT) {
		buzzer_u132_mute();
		oled_meter_etws_clear();
		errno = 0;
		int uart_rc = etws_uart_send_ctrl("ack", now_ms);
		if (uart_rc != 0) {
			P("etws: BOOT short press -> alert acknowledged/muted (etws_uart_send_ctrl(ack) failed: %d %s, errno=%d)\n",
			  uart_rc, etws_strerror(uart_rc), errno);
		} else {
			P("etws: BOOT short press -> alert acknowledged/muted\n");
		}
	} else if (ev == ETWS_BTN_LONG && g_etws_rx) {
		P("etws: BOOT long press -> injecting simulated earthquake\n");
		sdr_mutex_lock(&g_etws_eng_lock);
		int rc = etws_sim_inject(ETWS_SIM_EARTHQUAKE, &g_etws_rx->engine,
					 now_ms, etws_clock_now_unix_ms());
		sdr_mutex_unlock(&g_etws_eng_lock);
		if (rc < 0) P("etws: etws_sim_inject failed (%d: %s)\n", rc, etws_strerror(rc));
	}
}

typedef enum {
	BOOT_CANCEL_NONE = 0,
	BOOT_CANCEL_CONSOLE,
	BOOT_CANCEL_BUTTON,
} boot_cancel_src_t;

typedef enum {
	ATOM_PROBE_OK = 0,
	ATOM_PROBE_NO_REPLY,
	ATOM_PROBE_UART_NOT_READY,
	ATOM_PROBE_GPIO_STUCK_LOW,
	ATOM_PROBE_TX_ERR,
	ATOM_PROBE_DISABLED,
} atom_probe_res_t;

static atom_probe_res_t probe_atom_link_event(const char *ctrl_event, int *tx_err_out)
{
#if CONFIG_ETWS_UART_ENABLE && (CONFIG_ETWS_REMOTE_ACK_GPIO >= 0)
	if (!etws_uart_is_ready()) {
		g_atom_link_status = -1;
		oled_meter_set_atom_status(-1);
		return ATOM_PROBE_UART_NOT_READY;
	}
	if (etws_button_read_gpio(CONFIG_ETWS_REMOTE_ACK_GPIO)) {
		g_atom_link_status = -1;
		oled_meter_set_atom_status(-1);
		return ATOM_PROBE_GPIO_STUCK_LOW;
	}
	(void)sdr_atomic_set(&g_atom_probe_flag, 1);

	errno = 0;
	int tx_rc = etws_uart_send_ctrl(ctrl_event, esp_timer_get_time() / 1000);
	if (tx_rc != 0) {
		(void)sdr_atomic_set(&g_atom_probe_flag, 0);
		if (tx_err_out) *tx_err_out = tx_rc;
		g_atom_link_status = -1;
		oled_meter_set_atom_status(-1);
		return ATOM_PROBE_TX_ERR;
	}

	bool ok = false;
	int low_streak = 0;
	for (int i = 0; i < 22; i++) {
		sdr_sleep_ms(10);
		if (etws_button_read_gpio(CONFIG_ETWS_REMOTE_ACK_GPIO)) {
			if (++low_streak >= 3) {
				ok = true;
				break;
			}
		} else {
			low_streak = 0;
		}
	}
	if (ok) {
		for (int i = 0; i < 25 && etws_button_read_gpio(CONFIG_ETWS_REMOTE_ACK_GPIO); i++) {
			sdr_sleep_ms(10);
		}
	}

	/* Allow the Core 0 timer to observe returning HIGH before re-arming ACK detection. */
	sdr_sleep_ms(25);
	(void)sdr_atomic_set(&g_atom_probe_flag, 0);

	g_atom_link_status = ok ? 1 : -1;
	oled_meter_set_atom_status(g_atom_link_status);
	return ok ? ATOM_PROBE_OK : ATOM_PROBE_NO_REPLY;
#else
	(void)ctrl_event;
	(void)tx_err_out;
	return ATOM_PROBE_DISABLED;
#endif
}

static bool probe_atom_link(void)
{
	return probe_atom_link_event("hb", NULL) == ATOM_PROBE_OK;
}

typedef enum {
	NB_PROBE_IDLE = 0,
	NB_PROBE_WAIT_LOW,
	NB_PROBE_WAIT_HIGH,
} nb_probe_state_t;

typedef struct {
	bool allow_button_cancel;
	boot_cancel_src_t cancel_src;
	int64_t last_oled_us;
	int64_t last_atom_probe_us;
	int last_cells_shown;
	nb_probe_state_t nb_probe_state;
	int64_t nb_probe_deadline_us;
} app_autoscan_ctx_t;

static bool app_autoscan_probe_step(app_autoscan_ctx_t *st, int64_t now_us)
{
#if CONFIG_ETWS_UART_ENABLE && (CONFIG_ETWS_REMOTE_ACK_GPIO >= 0)
	if (!st) return false;
	switch (st->nb_probe_state) {
	case NB_PROBE_IDLE:
		if (st->last_atom_probe_us != 0 && (now_us - st->last_atom_probe_us) < 10000000) {
			return false;
		}
		st->last_atom_probe_us = now_us;
		if (!etws_uart_is_ready() || etws_button_read_gpio(CONFIG_ETWS_REMOTE_ACK_GPIO)) {
			g_atom_link_status = -1;
			oled_meter_set_atom_status(-1);
			return true;
		}
		(void)sdr_atomic_set(&g_atom_probe_flag, 1);
		if (etws_uart_send_ctrl("hb", now_us / 1000) != 0) {
			(void)sdr_atomic_set(&g_atom_probe_flag, 0);
			g_atom_link_status = -1;
			oled_meter_set_atom_status(-1);
			return true;
		}
		st->nb_probe_state = NB_PROBE_WAIT_LOW;
		st->nb_probe_deadline_us = now_us + 240000;
		return false;

	case NB_PROBE_WAIT_LOW:
		if (etws_button_read_gpio(CONFIG_ETWS_REMOTE_ACK_GPIO)) {
			st->nb_probe_state = NB_PROBE_WAIT_HIGH;
			st->nb_probe_deadline_us = now_us + 250000;
			g_atom_link_status = 1;
			oled_meter_set_atom_status(1);
			return true;
		}
		if (now_us >= st->nb_probe_deadline_us) {
			st->nb_probe_state = NB_PROBE_IDLE;
			(void)sdr_atomic_set(&g_atom_probe_flag, 0);
			g_atom_link_status = -1;
			oled_meter_set_atom_status(-1);
			return true;
		}
		return false;

	case NB_PROBE_WAIT_HIGH:
		if (!etws_button_read_gpio(CONFIG_ETWS_REMOTE_ACK_GPIO) ||
		    now_us >= st->nb_probe_deadline_us) {
			st->nb_probe_state = NB_PROBE_IDLE;
			(void)sdr_atomic_set(&g_atom_probe_flag, 0);
		}
		return false;
	}
	return false;
#else
	(void)st;
	(void)now_us;
	return false;
#endif
}

static void app_autoscan_probe_cleanup(app_autoscan_ctx_t *st)
{
	if (!st) return;
	if (st->nb_probe_state != NB_PROBE_IDLE) {
		st->nb_probe_state = NB_PROBE_IDLE;
		(void)sdr_atomic_set(&g_atom_probe_flag, 0);
	}
}

static bool app_autoscan_progress_cb(int32_t khz, int cells_found, int pct,
                                       bool band_boundary, void *ctx)
{
	app_autoscan_ctx_t *st = (app_autoscan_ctx_t *)ctx;
	if (sdr_console_getc() >= 0) {
		if (st) st->cancel_src = BOOT_CANCEL_CONSOLE;
		return false;
	}
	if (st && st->allow_button_cancel) {
		cell_scan_poll_button();
		bool btn_cancel = false;
		sdr_mutex_lock(&g_etws_btn_lock);
		btn_cancel = g_boot_cancel_requested;
		sdr_mutex_unlock(&g_etws_btn_lock);
		if (btn_cancel) {
			st->cancel_src = BOOT_CANCEL_BUTTON;
			return false;
		}
	}
	const int64_t now_us = esp_timer_get_time();
	bool probed = app_autoscan_probe_step(st, now_us);
	if (oled_meter_ready()) {
		if (!st || probed || band_boundary || st->last_oled_us == 0 ||
		    (now_us - st->last_oled_us >= 1000000) ||
		    cells_found != st->last_cells_shown) {
			oled_meter_scan_progress(khz, cells_found, pct);
			if (st) {
				st->last_oled_us = now_us;
				st->last_cells_shown = cells_found;
			}
		}
	}
	return true;
}

static int app_autoscan_scan_ranges(const int32_t (*ranges)[2], int nranges, int shifts,
                                    struct cell *out, int max, void *ctx, bool *cancelled_out)
{
	const scan_run_opts_t opts = {
		.evict_weakest = true,
		.progress_cb = app_autoscan_progress_cb,
		.cb_ctx = ctx,
	};
	return scan_run_ex(ranges, nranges, shifts, out, max, &opts, cancelled_out);
}

static int app_autoscan_save_prefs(const etws_lock_prefs_t *prefs, void *ctx)
{
	(void)ctx;
	if (!prefs) return -EINVAL;
	return etws_lock_prefs_save(prefs);
}

#if CONFIG_ETWS_MONITOR_ENABLE
static void boot_cancel_guard_begin(void)
{
	sdr_mutex_lock(&g_etws_btn_lock);
	g_boot_cancel_requested = false;
	g_boot_cancel_guard = true;
	(void)sdr_atomic_set(&g_boot_cancel_flag, 1);
	etws_button_init(&g_etws_btn);
	sdr_mutex_unlock(&g_etws_btn_lock);
}

static void boot_cancel_guard_end(void)
{
	/* Wait for the cancelling press to release so it cannot trigger ack/sim once unlocked. */
	for (int i = 0; i < 100 && etws_button_read_gpio(CONFIG_ETWS_BUTTON_GPIO); i++) {
		sdr_sleep_ms(20);
	}
	sdr_mutex_lock(&g_etws_btn_lock);
	g_boot_cancel_guard = false;
	g_boot_cancel_requested = false;
	(void)sdr_atomic_set(&g_boot_cancel_flag, 0);
	etws_button_init(&g_etws_btn);
	if (etws_button_read_gpio(CONFIG_ETWS_BUTTON_GPIO)) {
		int64_t now_ms = esp_timer_get_time() / 1000;
		g_etws_btn.raw_pressed = true;
		g_etws_btn.stable_pressed = true;
		g_etws_btn.long_fired = true;
		g_etws_btn.raw_change_ms = now_ms;
		g_etws_btn.press_start_ms = now_ms;
	}
	sdr_mutex_unlock(&g_etws_btn_lock);
}

static boot_cancel_src_t boot_cancel_check(void)
{
	if (sdr_console_getc() >= 0) return BOOT_CANCEL_CONSOLE;
	cell_scan_poll_button();
	bool req = false;
	sdr_mutex_lock(&g_etws_btn_lock);
	req = g_boot_cancel_requested;
	sdr_mutex_unlock(&g_etws_btn_lock);
	return req ? BOOT_CANCEL_BUTTON : BOOT_CANCEL_NONE;
}

static void boot_lock_fallback_after_button_cancel(const etws_lock_prefs_t *prefs,
                                                   const char *phase_label)
{
	int32_t fb_khz = 0;
	int16_t fb_pci = -1;
	autoscan_result_t fb_res = autoscan_resolve_fallback_target(prefs, &fb_khz, &fb_pci);
	if (fb_res == AUTOSCAN_RES_NO_TARGET || fb_khz <= 0) {
		P("autoscan: %s by BOOT button; no saved or fixed frequency, entering lte> shell\n",
		  phase_label);
		if (oled_meter_ready()) {
			oled_meter_splash(esp_sdr_get_freq_corr_ppb(), g_stored, "SHELL MODE (lte>)");
		}
		return;
	}
	P("autoscan: %s by BOOT button; NVS preserved, locking %s %ld.%ld MHz\n",
	  phase_label,
	  fb_res == AUTOSCAN_RES_FALLBACK_SAVED ? "saved" : "fixed",
	  (long)(fb_khz / 1000),
	  (long)((fb_khz % 1000) / 100));
	if (oled_meter_ready()) {
		char lock_msg[48];
		snprintf(lock_msg, sizeof(lock_msg), "LOCK %ld.%ldM",
			 (long)(fb_khz / 1000),
			 (long)((fb_khz % 1000) / 100));
		oled_meter_splash(esp_sdr_get_freq_corr_ppb(), g_stored, lock_msg);
	}
	play_scan_cue(BUZZER_CUE_SCAN_DONE);
	scan_lock(fb_khz, (int)fb_pci, g_stored ? 6 : CS_SHIFTS_WIDE);
	if (oled_meter_ready()) {
		oled_meter_splash(esp_sdr_get_freq_corr_ppb(), g_stored, "SHELL MODE (lte>)");
	}
}
#endif

static void copy_bounded(char *dst, size_t cap, const char *src)
{
	if (!dst || cap == 0) return;
	if (!src) {
		dst[0] = '\0';
		return;
	}
	size_t n = strnlen(src, cap - 1U);
	memcpy(dst, src, n);
	dst[n] = '\0';
}

static void etws_save_and_apply_cfg_locked(void)
{
	etws_config_sanitize(&g_etws_cfg);
	int rc = etws_config_save_nvs(&g_etws_cfg);
	oled_meter_set_tz_offset_min(g_etws_cfg.rule.tz_offset_min);
	if (g_etws_disp) {
		etws_dispatcher_update_config(g_etws_disp, &g_etws_cfg);
	}
	if (rc != 0) {
		P("etws: NVS save failed (%d: %s)\n", rc, etws_strerror(rc));
	}
}

static const char *radio_mode_name(radio_mode_t m)
{
	switch (m) {
	case RADIO_LTE_RX:       return "LTE_RX";
	case RADIO_WIFI_HANDOFF: return "WIFI_HANDOFF";
	case RADIO_WIFI_ACTIVE:  return "WIFI_ACTIVE";
	default:                 return "UNKNOWN";
	}
}

static void print_etws_config_summary(const etws_config_t *cfg)
{
	char summary[512];
	if (etws_config_format_summary(cfg, summary, sizeof(summary)) >= 0) {
		P("%s\n", summary);
	}
	P("payload_tpl=%s\n", cfg->payload_tpl);
}

static void cmd_etws_status(void)
{
	etws_config_t cfg;
	etws_lock_prefs_t lp;
	sdr_mutex_lock(&g_etws_cfg_lock);
	cfg = g_etws_cfg;
	lp = g_lock_prefs;
	sdr_mutex_unlock(&g_etws_cfg_lock);

	int64_t now_unix_ms = etws_clock_now_unix_ms();
	bool clk_ok = etws_clock_is_valid();
	char utc_iso[40], local_iso[40];
	(void)etws_api_format_iso_time(now_unix_ms, 0, utc_iso, sizeof(utc_iso));
	(void)etws_api_format_iso_time(now_unix_ms, cfg.rule.tz_offset_min, local_iso, sizeof(local_iso));

	P("etws: mode=%s monitor=%s lock_mode=%s saved_khz=%ld fixed_khz=%ld radio=%s oled=%s alert_active=%d buzzer=%s (vol=%u/10 style=%s)\n",
	  g_etws_disp ? "standalone-wifi" : "2-chip-uart",
	  CONFIG_ETWS_MONITOR_ENABLE ? "on" : "off",
	  etws_lock_mode_name(lp.mode),
	  lp.has_saved ? (long)lp.saved_khz : 0L,
	  (long)lp.fixed_khz,
	  radio_mode_name(radio_arbiter_mode()),
	  oled_meter_ready() ? "ready" : "headless",
	  oled_meter_is_alert_active() ? 1 : 0,
	  buzzer_u132_is_active() ? "active" : "idle",
	  (unsigned)buzzer_u132_get_volume(),
	  buzzer_u132_style_name(buzzer_u132_get_style()));
	if (!g_etws_disp) {
		P("note: 2-chip UART bridge mode (configure Wi-Fi & Home Assistant on ATOM Lite USB serial)\n");
	}

	P("clock: valid=%d src=%s unix_ms=%" PRId64 " utc=%s local=%s\n",
	  clk_ok ? 1 : 0, etws_clock_source_name(), now_unix_ms, utc_iso, local_iso);

	if (g_etws_rx) {
		etws_rx_stats_t rxs;
		etws_alert_t last = {0};
		bool has_last = false;
		uint32_t pri = 0, sec = 0, dup = 0;

		sdr_mutex_lock(&g_etws_eng_lock);
		etws_rx_get_stats(g_etws_rx, &rxs);
		pri = g_etws_rx->engine.primary_count;
		sec = g_etws_rx->engine.secondary_count;
		dup = g_etws_rx->engine.dup_dropped_count;
		has_last = g_etws_rx->engine.has_last_alert;
		if (has_last) last = g_etws_rx->engine.last_alert;
		sdr_mutex_unlock(&g_etws_eng_lock);

		P("rx: polls=%lu mib=%lu sib1=%lu pg_try=%lu pg_ok=%lu etws_ind=%lu si_try=%lu si_ok=%lu\n",
		  (unsigned long)rxs.polls, (unsigned long)rxs.mib_ok_count,
		  (unsigned long)rxs.sib1_ok_count, (unsigned long)rxs.paging_attempts,
		  (unsigned long)rxs.paging_decoded, (unsigned long)rxs.etws_indications,
		  (unsigned long)rxs.si_attempts, (unsigned long)rxs.si_decoded);
		P("engine: primary=%lu secondary=%lu dup_dropped=%lu\n",
		  (unsigned long)pri, (unsigned long)sec, (unsigned long)dup);
		if (has_last) {
			P("last_alert: cat=%s id=0x%04X sn=0x%04X test=%d sim=%d text=%s\n",
			  etws_category_name(last.category), (unsigned)last.message_id,
			  (unsigned)last.serial_number, last.is_test ? 1 : 0,
			  last.simulated ? 1 : 0, last.text_utf8);
		}
	}

	if (g_etws_disp) {
		etws_dispatcher_stats_t dst;
		etws_dispatcher_get_stats(g_etws_disp, &dst);
		P("api_disp: enq=%lu drop=%lu sec_upd=%lu skip=%lu ok=%lu err=%lu http=%d rc=%d rule=%s status=%s\n",
		  (unsigned long)dst.enqueued_count, (unsigned long)dst.dropped_count,
		  (unsigned long)dst.secondary_updated_count, (unsigned long)dst.skipped_count,
		  (unsigned long)dst.sent_ok_count, (unsigned long)dst.sent_err_count,
		  dst.last_http_status, dst.last_err,
		  etws_rule_reason_name(dst.last_rule_decision),
		  dst.last_status[0] ? dst.last_status : "IDLE");
	}

	radio_arbiter_stats_t ast;
	radio_arbiter_get_stats(&ast);
	P("arbiter: wifi_try=%lu wifi_ok=%lu wifi_fail=%lu wifi_rel=%lu sdr_susp=%lu sdr_res=%lu\n",
	  (unsigned long)ast.wifi_acquire_attempts, (unsigned long)ast.wifi_acquire_ok,
	  (unsigned long)ast.wifi_acquire_fail, (unsigned long)ast.wifi_releases,
	  (unsigned long)ast.sdr_suspends, (unsigned long)ast.sdr_resumes);

	P("uart_bridge: ready=%d gpio=%d baud=%lu frames_sent=%lu atom_link=%s\n",
	  etws_uart_is_ready() ? 1 : 0, etws_uart_tx_gpio(),
	  (unsigned long)etws_uart_baud(), (unsigned long)etws_uart_frames_sent(),
	  g_atom_link_status > 0 ? "OK" : (g_atom_link_status < 0 ? "NO_REPLY" : "UNKNOWN"));

	char lock_sum[192];
	if (etws_lock_prefs_format_summary(&lp, lock_sum, sizeof(lock_sum)) >= 0) {
		P("lock_cfg: %s\n", lock_sum);
	}
	print_etws_config_summary(&cfg);
}

static void cmd_etws(char **w, int n)
{
	if (n == 2 && !strcmp(w[1], "status")) {
		cmd_etws_status();
		return;
	}
	if (n >= 2 && !strcmp(w[1], "lock")) {
		if (n == 3 && !strcmp(w[2], "show")) {
			etws_lock_prefs_t lp;
			sdr_mutex_lock(&g_etws_cfg_lock);
			lp = g_lock_prefs;
			sdr_mutex_unlock(&g_etws_cfg_lock);
			P("etws lock: mode=%s fixed_khz=%ld fixed_pci=%d has_saved=%d saved_khz=%ld "
			  "saved_pci=%d saved_band=%u saved_signal_db=%.1f saved_snr_db=%.1f scan_count=%lu\n",
			  etws_lock_mode_name(lp.mode),
			  (long)lp.fixed_khz, (int)lp.fixed_pci,
			  lp.has_saved ? 1 : 0, (long)lp.saved_khz, (int)lp.saved_pci,
			  (unsigned)lp.saved_band, (double)lp.saved_signal_db, (double)lp.saved_snr_db,
			  (unsigned long)lp.scan_count);
			return;
		}
		if (n == 4 && !strcmp(w[2], "mode")) {
			etws_lock_mode_t new_mode;
			if (!strcmp(w[3], "autoscan")) new_mode = ETWS_LOCK_MODE_AUTOSCAN;
			else if (!strcmp(w[3], "fixed")) new_mode = ETWS_LOCK_MODE_FIXED;
			else {
				P("usage: etws lock mode <autoscan|fixed>\n");
				return;
			}
			sdr_mutex_lock(&g_etws_cfg_lock);
			g_lock_prefs.mode = new_mode;
			etws_lock_prefs_sanitize(&g_lock_prefs);
			etws_lock_prefs_t copy = g_lock_prefs;
			sdr_mutex_unlock(&g_etws_cfg_lock);
			int lrc = etws_lock_prefs_save(&copy);
			P("etws lock: mode=%s (%s)\n", etws_lock_mode_name(copy.mode),
			  lrc == 0 ? "saved" : etws_strerror(lrc));
			return;
		}
		if ((n == 4 || n == 5) && !strcmp(w[2], "freq")) {
			int32_t new_khz = 0;
			long new_pci = -1;
			if (!strcmp(w[3], "0")) {
				if (n == 5 && w[4][0] != '\0') {
					P("usage: etws lock freq <MHz|0> [PCI] (PCI cannot be set when frequency is 0)\n");
					return;
				}
				new_khz = 0;
				new_pci = -1;
			} else {
				if (!cell_scan_parse_mhz_khz(w[3], &new_khz)) {
					P("etws lock freq: invalid frequency '%s' (expected 1840.0..2780.0 MHz, or 0 to disable)\n",
					  w[3]);
					return;
				}
				if (n == 5 && !cell_scan_parse_int_range(w[4], 0, 503, &new_pci)) {
					P("etws lock freq: invalid PCI '%s' (expected 0..503)\n", w[4]);
					return;
				}
			}
			sdr_mutex_lock(&g_etws_cfg_lock);
			g_lock_prefs.fixed_khz = new_khz;
			g_lock_prefs.fixed_pci = (int16_t)new_pci;
			etws_lock_prefs_sanitize(&g_lock_prefs);
			etws_lock_prefs_t copy = g_lock_prefs;
			sdr_mutex_unlock(&g_etws_cfg_lock);
			int lrc = etws_lock_prefs_save(&copy);
			if (copy.fixed_khz == 0) {
				P("etws lock: fixed_khz=0 (disabled; %s)\n", lrc == 0 ? "saved" : etws_strerror(lrc));
			} else {
				P("etws lock: fixed=%ld.%ld MHz pci=%d (%s)\n",
				  (long)(copy.fixed_khz / 1000), (long)((copy.fixed_khz % 1000) / 100),
				  (int)copy.fixed_pci, lrc == 0 ? "saved" : etws_strerror(lrc));
			}
			return;
		}
		if (n == 3 && !strcmp(w[2], "reset")) {
			int rrc = etws_lock_prefs_reset();
			sdr_mutex_lock(&g_etws_cfg_lock);
			etws_lock_prefs_init_defaults(&g_lock_prefs);
			etws_lock_prefs_t copy = g_lock_prefs;
			sdr_mutex_unlock(&g_etws_cfg_lock);
			char sum[192];
			if (etws_lock_prefs_format_summary(&copy, sum, sizeof(sum)) < 0) {
				snprintf(sum, sizeof(sum), "mode=%s", etws_lock_mode_name(copy.mode));
			}
			P("etws lock: reset to Kconfig defaults (%s; %s)\n",
			  rrc == 0 ? "NVS erased" : etws_strerror(rrc), sum);
			return;
		}
		P("usage: etws lock <show | mode <autoscan|fixed> | freq <MHz|0> [PCI] | reset>\n");
		return;
	}
	if (n == 3 && !strcmp(w[1], "sim")) {
		etws_sim_preset_t preset;
		if (!etws_sim_from_name(w[2], &preset)) {
			P("usage: etws sim <eq|tsunami|eqtsunami|jalert|test>\n");
			return;
		}
		if (!g_etws_rx) {
			P("etws sim: receiver not initialized\n");
			return;
		}
		int64_t now_ms = esp_timer_get_time() / 1000;
		sdr_mutex_lock(&g_etws_eng_lock);
		int rc = etws_sim_inject(preset, &g_etws_rx->engine, now_ms, etws_clock_now_unix_ms());
		sdr_mutex_unlock(&g_etws_eng_lock);
		if (rc < 0) {
			P("etws sim: failed for preset=%s: %d (%s)\n",
			  etws_sim_preset_name(preset), rc, etws_strerror(rc));
		} else {
			P("etws sim: preset=%s events=%d\n", etws_sim_preset_name(preset), rc);
		}
		return;
	}
	if (n == 2 && !strcmp(w[1], "ack")) {
		buzzer_u132_mute();
		oled_meter_etws_clear();
		errno = 0;
		int uart_rc = etws_uart_send_ctrl("ack", esp_timer_get_time() / 1000);
		if (uart_rc != 0) {
			P("etws: alert acknowledged (buzzer muted, OLED cleared; etws_uart_send_ctrl(ack) failed: %d %s, errno=%d)\n",
			  uart_rc, etws_strerror(uart_rc), errno);
		} else {
			P("etws: alert acknowledged (buzzer muted, OLED cleared, UART ack sent)\n");
		}
		return;
	}
	if (n >= 2 && !strcmp(w[1], "uart")) {
		if (n == 3 && !strcmp(w[2], "test")) {
#if CONFIG_ETWS_UART_ENABLE && (CONFIG_ETWS_REMOTE_ACK_GPIO >= 0)
			int tx_rc = 0;
			atom_probe_res_t res = probe_atom_link_event("ping", &tx_rc);
			switch (res) {
			case ATOM_PROBE_OK:
				P("etws uart test: sent UART ping on GPIO%d (%lu baud), atom_reply(GPIO%d)=PONG OK\n",
				  etws_uart_tx_gpio(), (unsigned long)etws_uart_baud(),
				  CONFIG_ETWS_REMOTE_ACK_GPIO);
				break;
			case ATOM_PROBE_NO_REPLY:
				P("etws uart test: sent UART ping on GPIO%d (%lu baud), atom_reply(GPIO%d)=NO_REPLY\n",
				  etws_uart_tx_gpio(), (unsigned long)etws_uart_baud(),
				  CONFIG_ETWS_REMOTE_ACK_GPIO);
				break;
			case ATOM_PROBE_UART_NOT_READY:
				P("etws uart test: UART not ready on GPIO%d (not sent)\n",
				  etws_uart_tx_gpio());
				break;
			case ATOM_PROBE_GPIO_STUCK_LOW:
				P("etws uart test: GPIO%d stuck LOW (not sent)\n",
				  CONFIG_ETWS_REMOTE_ACK_GPIO);
				break;
			case ATOM_PROBE_TX_ERR:
				P("etws uart test: etws_uart_send_ctrl(ping) failed: %d (%s, errno=%d)\n",
				  tx_rc, etws_strerror(tx_rc), errno);
				break;
			default:
				P("etws uart test: UART bridge or remote ACK GPIO disabled\n");
				break;
			}
#else
			errno = 0;
			int rc = etws_uart_send_ctrl("ping", esp_timer_get_time() / 1000);
			if (rc == 0) {
				P("etws uart test: sent UART ping on GPIO%d (%lu baud)\n",
				  etws_uart_tx_gpio(), (unsigned long)etws_uart_baud());
			} else {
				P("etws uart test: UART ping failed: %d (%s, ready=%d, errno=%d)\n",
				  rc, etws_strerror(rc), etws_uart_is_ready() ? 1 : 0, errno);
			}
#endif
			return;
		}
		P("usage: etws uart test\n");
		return;
	}
	if (n >= 3 && !strcmp(w[1], "time")) {
		if (n == 3 && !strcmp(w[2], "show")) {
			etws_config_t cfg;
			sdr_mutex_lock(&g_etws_cfg_lock);
			cfg = g_etws_cfg;
			sdr_mutex_unlock(&g_etws_cfg_lock);
			int64_t now_ms = etws_clock_now_unix_ms();
			char utc_iso[40], local_iso[40];
			(void)etws_api_format_iso_time(now_ms, 0, utc_iso, sizeof(utc_iso));
			(void)etws_api_format_iso_time(now_ms, cfg.rule.tz_offset_min, local_iso, sizeof(local_iso));
			P("etws time: valid=%d src=%s unix_ms=%" PRId64 " utc=%s local=%s\n",
			  etws_clock_is_valid() ? 1 : 0, etws_clock_source_name(),
			  now_ms, utc_iso, local_iso);
			return;
		}
		if (n == 4 && !strcmp(w[2], "set")) {
			int64_t sec = 0;
			if (!cell_scan_parse_i64_range(w[3], INT64_C(1700000000), INT64_C(4102444800), &sec)) {
				P("etws time set: invalid unix_sec '%s' (expected 1700000000..4102444800)\n", w[3]);
				return;
			}
			etws_clock_set_manual((int64_t)sec * INT64_C(1000));
			etws_config_t cfg;
			sdr_mutex_lock(&g_etws_cfg_lock);
			cfg = g_etws_cfg;
			sdr_mutex_unlock(&g_etws_cfg_lock);
			char utc_iso[40], local_iso[40];
			int64_t now_ms = etws_clock_now_unix_ms();
			(void)etws_api_format_iso_time(now_ms, 0, utc_iso, sizeof(utc_iso));
			(void)etws_api_format_iso_time(now_ms, cfg.rule.tz_offset_min, local_iso, sizeof(local_iso));
			P("etws time: set manual utc=%s local=%s\n", utc_iso, local_iso);
			return;
		}
		P("usage: etws time <show | set <unix_sec>>\n");
		return;
	}
	if (n >= 3 && !strcmp(w[1], "wifi")) {
		if (n != 3 && n != 4) {
			P("usage: etws wifi <ssid> [<pass>]\n");
			return;
		}
		sdr_mutex_lock(&g_etws_cfg_lock);
		copy_bounded(g_etws_cfg.wifi_ssid, sizeof(g_etws_cfg.wifi_ssid), w[2]);
		copy_bounded(g_etws_cfg.wifi_pass, sizeof(g_etws_cfg.wifi_pass), n == 4 ? w[3] : "");
		etws_save_and_apply_cfg_locked();
		const char *pass_mask = g_etws_cfg.wifi_pass[0] ? "****" : "(empty)";
		P("etws wifi: saved ssid=%s pass=%s\n", g_etws_cfg.wifi_ssid, pass_mask);
		sdr_mutex_unlock(&g_etws_cfg_lock);
		if (!g_etws_disp) {
			P("note: saved to XIAO NVS, but standalone Wi-Fi is not active in 2-chip firmware; configure ATOM Lite instead\n");
		}
		return;
	}
	if (n >= 3 && !strcmp(w[1], "api")) {
		if (n == 3 && !strcmp(w[2], "show")) {
			etws_config_t cfg;
			sdr_mutex_lock(&g_etws_cfg_lock);
			cfg = g_etws_cfg;
			sdr_mutex_unlock(&g_etws_cfg_lock);
			print_etws_config_summary(&cfg);
			return;
		}
		if (n == 3 && !strcmp(w[2], "test")) {
			if (!g_etws_disp) {
				P("etws: standalone Wi-Fi API disabled (2-chip mode); run 'etws uart test' or test from ATOM Lite CLI\n");
				return;
			}
			etws_alert_t test_alert = {
				.message_id = 0x1103U,
				.serial_number = 0x0001U,
				.category = ETWS_CAT_TEST,
				.warning_type_code = 3U,
				.has_primary = true,
				.has_secondary = true,
				.is_test = true,
				.simulated = true,
				.rx_unix_ms = etws_clock_now_unix_ms(),
			};
			snprintf(test_alert.text_utf8, sizeof(test_alert.text_utf8), "ETWS API TEST");
			int rc = etws_dispatcher_enqueue_bypass_rules(g_etws_disp, &test_alert);
			P("etws api test: enqueue rc=%d (%s; run 'etws status' after a few seconds)\n",
			  rc, etws_strerror(rc));
			return;
		}
		if (n == 4 && !strcmp(w[2], "url")) {
			char url_err[96];
			if (!cell_scan_validate_http_url(w[3], url_err, sizeof(url_err))) {
				P("etws api url: invalid URL '%s': %s\n", w[3], url_err);
				return;
			}
			sdr_mutex_lock(&g_etws_cfg_lock);
			copy_bounded(g_etws_cfg.api_url, sizeof(g_etws_cfg.api_url), w[3]);
			etws_save_and_apply_cfg_locked();
			P("etws api: url=%s (saved)\n", g_etws_cfg.api_url);
			sdr_mutex_unlock(&g_etws_cfg_lock);
			if (!g_etws_disp) {
				P("note: saved to XIAO NVS, but standalone Wi-Fi is not active in 2-chip firmware; configure ATOM Lite instead\n");
			}
			return;
		}
		if (n == 4 && !strcmp(w[2], "token")) {
			char masked[16];
			sdr_mutex_lock(&g_etws_cfg_lock);
			copy_bounded(g_etws_cfg.api_bearer, sizeof(g_etws_cfg.api_bearer), w[3]);
			etws_save_and_apply_cfg_locked();
			etws_config_redact_bearer(g_etws_cfg.api_bearer, masked, sizeof(masked));
			sdr_mutex_unlock(&g_etws_cfg_lock);
			P("etws api: token=%s (saved)\n", masked);
			if (!g_etws_disp) {
				P("note: saved to XIAO NVS, but standalone Wi-Fi is not active in 2-chip firmware; configure ATOM Lite instead\n");
			}
			return;
		}
		if (n == 4 && !strcmp(w[2], "enable")) {
			bool en;
			if (!strcmp(w[3], "1") || !strcmp(w[3], "on") || !strcmp(w[3], "true")) en = true;
			else if (!strcmp(w[3], "0") || !strcmp(w[3], "off") || !strcmp(w[3], "false")) en = false;
			else {
				P("usage: etws api enable <0|1>\n");
				return;
			}
			sdr_mutex_lock(&g_etws_cfg_lock);
			g_etws_cfg.api_enabled = en;
			etws_save_and_apply_cfg_locked();
			sdr_mutex_unlock(&g_etws_cfg_lock);
			P("etws api: enabled=%d (saved)\n", en ? 1 : 0);
			if (!g_etws_disp) {
				P("note: saved to XIAO NVS, but standalone Wi-Fi is not active in 2-chip firmware; configure ATOM Lite instead\n");
			}
			return;
		}
		if ((n == 4 || n == 6) && !strcmp(w[2], "window")) {
			bool win_en;
			if (!strcmp(w[3], "1") || !strcmp(w[3], "on")) win_en = true;
			else if (!strcmp(w[3], "0") || !strcmp(w[3], "off")) win_en = false;
			else {
				P("usage: etws api window <on|off> [<HH:MM> <HH:MM>]\n");
				return;
			}
			uint16_t start_min = 0, end_min = 0;
			if (n == 6 && (!cell_scan_parse_hhmm(w[4], &start_min) || !cell_scan_parse_hhmm(w[5], &end_min))) {
				P("usage: etws api window <on|off> <HH:MM> <HH:MM>\n");
				return;
			}
			sdr_mutex_lock(&g_etws_cfg_lock);
			g_etws_cfg.rule.time_window_enabled = win_en;
			if (n == 6) {
				g_etws_cfg.rule.start_min = start_min;
				g_etws_cfg.rule.end_min = end_min;
			}
			etws_save_and_apply_cfg_locked();
			start_min = g_etws_cfg.rule.start_min;
			end_min = g_etws_cfg.rule.end_min;
			sdr_mutex_unlock(&g_etws_cfg_lock);
			P("etws api: window=%s (%02u:%02u..%02u:%02u) saved\n",
			  win_en ? "on" : "off",
			  (unsigned)(start_min / 60U), (unsigned)(start_min % 60U),
			  (unsigned)(end_min / 60U), (unsigned)(end_min % 60U));
			if (!g_etws_disp) {
				P("note: saved to XIAO NVS, but standalone Wi-Fi is not active in 2-chip firmware; configure ATOM Lite instead\n");
			}
			return;
		}
		P("usage: etws api <show|test|url <u...>|token <t...>|enable <0|1>|window <on|off> [HH:MM HH:MM]>\n");
		return;
	}
	P("usage: etws <status | lock <...> | sim <preset> | ack | uart test | time <show|set> | api <...> | wifi <ssid> [pass]>\n");
}

static void cmd_buzzer(char **w, int n)
{
	if (n == 1 || (n == 2 && !strcmp(w[1], "status"))) {
		P("buzzer: vol=%u/10 style=%s active=%d\n",
		  (unsigned)buzzer_u132_get_volume(),
		  buzzer_u132_style_name(buzzer_u132_get_style()),
		  buzzer_u132_is_active() ? 1 : 0);
		return;
	}
	if (n == 2 && !strcmp(w[1], "test")) {
		buzzer_u132_trigger(ETWS_CAT_TEST, true);
		P("buzzer: test beep triggered (vol=%u/10)\n", (unsigned)buzzer_u132_get_volume());
		return;
	}
	if (n == 2 && !strcmp(w[1], "mute")) {
		buzzer_u132_mute();
		P("buzzer: muted\n");
		return;
	}
	if (n == 3 && !strcmp(w[1], "vol")) {
		long v = 0;
		if (!cell_scan_parse_int_range(w[2], 1, 10, &v)) {
			P("usage: buzzer vol <1..10>\n");
			return;
		}
		if (buzzer_u132_set_volume((uint8_t)v) == 0) {
			int prc = etws_buzzer_prefs_save((uint8_t)v, (uint8_t)buzzer_u132_get_style());
			if (prc == 0) {
				P("buzzer: vol=%ld/10 (saved)\n", v);
			} else {
				P("buzzer: vol=%ld/10 (RAM only; NVS save failed: %d %s)\n",
				  v, prc, etws_strerror(prc));
			}
			const char *pv = (buzzer_u132_get_style() == BUZZER_STYLE_BEEP) ? "test" : "chime";
			(void)buzzer_u132_preview(pv);
		}
		return;
	}
	if (n == 3 && !strcmp(w[1], "style")) {
		buzzer_style_t sty;
		if (!strcmp(w[2], "chime")) sty = BUZZER_STYLE_CHIME;
		else if (!strcmp(w[2], "beep")) sty = BUZZER_STYLE_BEEP;
		else {
			P("usage: buzzer style <chime|beep>\n");
			return;
		}
		(void)buzzer_u132_set_style(sty);
		int prc = etws_buzzer_prefs_save(buzzer_u132_get_volume(), (uint8_t)sty);
		if (prc == 0) {
			P("buzzer: style=%s (saved)\n", buzzer_u132_style_name(sty));
		} else {
			P("buzzer: style=%s (RAM only; NVS save failed: %d %s)\n",
			  buzzer_u132_style_name(sty), prc, etws_strerror(prc));
		}
		(void)buzzer_u132_preview(sty == BUZZER_STYLE_BEEP ? "beep" : "chime");
		return;
	}
	if (n == 3 && !strcmp(w[1], "play")) {
		int prc = buzzer_u132_preview(w[2]);
		if (prc == 0) {
			P("buzzer: playing '%s' once (vol=%u/10)\n", w[2], (unsigned)buzzer_u132_get_volume());
		} else if (prc == -ENODEV) {
			P("buzzer: driver not initialized (%s)\n", etws_strerror(prc));
		} else {
			P("buzzer: unknown preset '%s' (expected chime|eqtsunami|beep|tsunami|jalert|test|scan_start|scan_done)\n", w[2]);
		}
		return;
	}
	P("usage: buzzer [status | vol <1..10> | style <chime|beep> | play <preset> | test | mute]\n");
}

static void run_autoscan_flow(bool boot_mode, bool do_lock)
{
	etws_lock_prefs_t prefs;
	sdr_mutex_lock(&g_etws_cfg_lock);
	prefs = g_lock_prefs;
	sdr_mutex_unlock(&g_etws_cfg_lock);

	P("autoscan: scanning JP LTE bands (%s)\n",
	  boot_mode ? "BOOT button: monitor saved freq, any key: lte> shell" : "press any key to cancel");
	play_scan_cue(BUZZER_CUE_SCAN_START);
	(void)probe_atom_link();
	app_autoscan_ctx_t actx = {
		.allow_button_cancel = boot_mode,
		.cancel_src = BOOT_CANCEL_NONE,
		.last_oled_us = 0,
		.last_atom_probe_us = esp_timer_get_time(),
		.last_cells_shown = -1,
	};
	const autoscan_ops_t ops = {
		.scan_ranges = app_autoscan_scan_ranges,
		.save_prefs = app_autoscan_save_prefs,
		.ctx = &actx,
	};
	autoscan_outcome_t outcome;
	(void)autoscan_execute(&ops, g_stored, g_stored ? 3 : CS_SHIFTS_WIDE,
	                       g_cells, SCAN_CELLS_MAX, &prefs, &outcome);
	app_autoscan_probe_cleanup(&actx);
#if CONFIG_ETWS_MONITOR_ENABLE
	if (boot_mode) {
		boot_cancel_guard_end();
	}
#endif

	if (outcome.result == AUTOSCAN_RES_CANCELLED) {
		if (boot_mode) g_n = -1;
#if CONFIG_ETWS_MONITOR_ENABLE
		if (boot_mode && actx.cancel_src == BOOT_CANCEL_BUTTON) {
			boot_lock_fallback_after_button_cancel(&prefs, "stopped mid-scan");
			return;
		}
#endif
		P("autoscan: %s\n",
		  boot_mode ? "cancelled mid-scan; NVS preserved, entering lte> shell"
		            : "cancelled by user (NVS preserved)");
		if (oled_meter_ready()) {
			oled_meter_splash(esp_sdr_get_freq_corr_ppb(), g_stored, "SHELL MODE (lte>)");
		}
		return;
	}

	if (outcome.prefs_updated) {
		sdr_mutex_lock(&g_etws_cfg_lock);
		g_lock_prefs = prefs;
		sdr_mutex_unlock(&g_etws_cfg_lock);
	}
	if (outcome.save_err != 0) {
		P("autoscan: NVS save failed (%d: %s)%s\n",
		  outcome.save_err, etws_strerror(outcome.save_err),
		  boot_mode ? "; continuing with RAM lock target" : "");
	}
	if (outcome.cells_found > 0) {
		g_n = outcome.cells_found;
		scan_print(g_cells, g_n);
		calibrate();
		P("autoscan: %s B%u %ld.%ld MHz PCI %d sig=%.1f dB snr=%.1f dB%s\n",
		  boot_mode ? "selected" : "strongest cell",
		  (unsigned)autoscan_effective_band(&outcome.best_cell),
		  (long)(outcome.lock_khz / 1000),
		  (long)((outcome.lock_khz % 1000) / 100),
		  outcome.best_cell.pci,
		  (double)outcome.best_cell.signal_db,
		  (double)outcome.best_cell.snr_db,
		  boot_mode ? "" : (outcome.save_err == 0 ? " (saved)" : " (RAM only)"));
	} else {
		if (!boot_mode) g_n = 0;
		P("autoscan: no valid cells found (scan_err=%d %s)\n",
		  outcome.scan_err, outcome.scan_err ? etws_strerror(outcome.scan_err) : "none");
		if (outcome.lock_khz > 0) {
			P("autoscan: fallback target %ld.%ld MHz (%s)\n",
			  (long)(outcome.lock_khz / 1000),
			  (long)((outcome.lock_khz % 1000) / 100),
			  outcome.result == AUTOSCAN_RES_FALLBACK_SAVED ? "saved" : "fixed");
		}
	}

	if (!do_lock) {
		play_scan_cue(BUZZER_CUE_SCAN_DONE);
		return;
	}

	if (outcome.lock_khz > 0) {
		if (oled_meter_ready()) {
			char lock_msg[48];
			snprintf(lock_msg, sizeof(lock_msg), "LOCK %ld.%ldM",
				 (long)(outcome.lock_khz / 1000),
				 (long)((outcome.lock_khz % 1000) / 100));
			oled_meter_splash(esp_sdr_get_freq_corr_ppb(), g_stored, lock_msg);
		}
		play_scan_cue(BUZZER_CUE_SCAN_DONE);
		scan_lock(outcome.lock_khz, outcome.lock_pci, g_stored ? 6 : CS_SHIFTS_WIDE);
		if (oled_meter_ready()) {
			oled_meter_splash(esp_sdr_get_freq_corr_ppb(), g_stored, "SHELL MODE (lte>)");
		}
	} else {
		P("autoscan: no cells found and no fallback target (scan_err=%d %s)%s\n",
		  outcome.scan_err,
		  outcome.scan_err ? etws_strerror(outcome.scan_err) : "0 cells",
		  boot_mode ? "; entering lte> shell" : "; cannot lock");
		if (boot_mode && oled_meter_ready()) {
			oled_meter_splash(esp_sdr_get_freq_corr_ppb(), g_stored, "NO CELLS FOUND");
		}
		play_scan_cue(BUZZER_CUE_SCAN_DONE);
	}
}

static void cmd_autoscan(char **w, int n)
{
	bool do_lock = false;
	if (n == 2 && !strcmp(w[1], "lock")) {
		do_lock = true;
	} else if (n != 1) {
		P("usage: autoscan [lock]\n");
		return;
	}
	run_autoscan_flow(false, do_lock);
}

/* The commands that need the radio or the scan buffers (scan_init). */
static bool needs_radio(const char *c)
{
	return !strcmp(c, "scan") || !strcmp(c, "autoscan") || !strcmp(c, "timescan") ||
	       !strcmp(c, "lock") || !strcmp(c, "selftest") || !strcmp(c, "diag") ||
	       !strcmp(c, "gain");
}

static bool run(char **w, int n)
{
	if (!strcmp(w[0], "help") || !strcmp(w[0], "?")) {
		if (n == 2) {
			const char *u = cell_scan_cli_usage_for_cmd(w[1]);
			if (u) {
				P("%s\n", u);
				return true;
			}
		}
		P("%s\n", cell_scan_cli_help_text());
		return true;
	}
	if (g_start_rc != 0 && needs_radio(w[0])) {
		P("%s: not available, the start failed (%d); see the lines printed after reset\n", w[0], g_start_rc);
		return true;
	}
	if (!strcmp(w[0], "scan")) {
		if (n > 3) P("%s\n", cell_scan_cli_usage_for_cmd("scan"));
		else cmd_scan(w, n);
	} else if (!strcmp(w[0], "autoscan")) {
		cmd_autoscan(w, n);
	} else if (!strcmp(w[0], "timescan")) {
		cmd_timescan(w, n);
	} else if (!strcmp(w[0], "time")) {
		if (n != 1) P("%s\n", cell_scan_cli_usage_for_cmd("time"));
		else cmd_time();
	} else if (!strcmp(w[0], "lock")) {
		if (n != 2 && n != 3) {
			P("%s\n", cell_scan_cli_usage_for_cmd("lock"));
			return true;
		}
		int32_t khz = 0;
		long target_pci = -1;
		if (!cell_scan_parse_mhz_khz(w[1], &khz)) {
			P("lock: invalid frequency '%s' (expected 1840.0..2780.0 MHz)\n", w[1]);
			return true;
		}
		if (n == 3 && !cell_scan_parse_int_range(w[2], 0, 503, &target_pci)) {
			P("lock: invalid PCI '%s' (expected 0..503)\n", w[2]);
			return true;
		}
		scan_lock(khz, (int)target_pci, g_stored ? 6 : CS_SHIFTS_WIDE);
		if (oled_meter_ready()) {
			oled_meter_splash(esp_sdr_get_freq_corr_ppb(), g_stored, "SHELL MODE (lte>)");
		}
	} else if (!strcmp(w[0], "xtal")) {
		cmd_xtal(w, n);
	} else if (!strcmp(w[0], "oled")) {
		if (n == 2 && !strcmp(w[1], "rot")) oled_meter_toggle_flip();
		else if (n == 2 && !strcmp(w[1], "test")) oled_meter_test_pattern();
		else P("%s\n", cell_scan_cli_usage_for_cmd("oled"));
	} else if (!strcmp(w[0], "etws")) {
		cmd_etws(w, n);
	} else if (!strcmp(w[0], "buzzer")) {
		cmd_buzzer(w, n);
	} else if (!strcmp(w[0], "selftest")) {
		if (n != 1) P("%s\n", cell_scan_cli_usage_for_cmd("selftest"));
		else scan_selftest();
	} else if (!strcmp(w[0], "diag")) { /* one raster point, every step printed; the crystal is not stored */
		if (n != 2) {
			P("%s\n", cell_scan_cli_usage_for_cmd("diag"));
			return true;
		}
		int32_t k = 0;
		if (!cell_scan_parse_mhz_khz(w[1], &k)) {
			P("diag: invalid frequency '%s' (expected 1840.0..2780.0 MHz)\n", w[1]);
			return true;
		}
		const int32_t r[1][2] = {{k, k}};
		scan_diag = 1;
		P("diag: ppb %ld\n", (long)esp_sdr_get_freq_corr_ppb());
		g_n = scan_run(r, 1, CS_SHIFTS_WIDE, g_cells, SCAN_CELLS_MAX);
		scan_diag = 0;
		scan_print(g_cells, g_n);
	} else if (!strcmp(w[0], "gain")) {
		if (n != 2) {
			P("%s\n", cell_scan_cli_usage_for_cmd("gain"));
			return true;
		}
		long g = 0;
		if (!cell_scan_parse_int_range(w[1], 0, 80, &g)) {
			P("gain: invalid value '%s' (expected 0..80)\n", w[1]);
			return true;
		}
		int rc = esp_sdr_rx_set_gain((int)g);
		P("gain %ld: %d (%s)\n", g, rc, etws_strerror(rc));
	} else if (!strcmp(w[0], "ppb")) {
		if (n != 2) {
			P("%s\n", cell_scan_cli_usage_for_cmd("ppb"));
			return true;
		}
		long p = 0;
		if (!cell_scan_parse_int_range(w[1], -200000, 200000, &p)) {
			P("ppb: invalid value '%s' (expected -200000..200000)\n", w[1]);
			return true;
		}
		int rc = esp_sdr_set_freq_corr_ppb((int32_t)p);
		P("ppb %ld: %d (%s)\n", p, rc, etws_strerror(rc));
	} else if (!strcmp(w[0], "heap")) {
		if (n != 1) {
			P("%s\n", cell_scan_cli_usage_for_cmd("heap"));
			return true;
		}
		P("heap int_free=%u int_min=%u int_largest=%u psram_free=%u stack_unused=%u reset=%d up_s=%lld\n",
		  (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
		  (unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL),
		  (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL),
		  (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM), (unsigned)uxTaskGetStackHighWaterMark(NULL),
		  (int)esp_reset_reason(), (long long)(esp_timer_get_time() / 1000000));
	} else {
		return false;
	}
	return true;
}

static int no_sim(const char *hex, size_t len) { (void)hex; (void)len; return -1; }
static bool sim_none(void) { return false; }
static const char *sim_clear(void) { return "no SIM in this firmware"; }

static void etws_btn_task(void *arg)
{
	(void)arg;
	for (;;) {
		cell_scan_poll_button();
		vTaskDelay(pdMS_TO_TICKS(50));
	}
}

static void init_etws_subsystems(void)
{
	esp_err_t nvs_err = nvs_flash_init();
	if (nvs_err == ESP_ERR_NVS_NO_FREE_PAGES || nvs_err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
		if (nvs_flash_erase() == ESP_OK) {
			(void)nvs_flash_init();
		}
	}

	sdr_mutex_lock(&g_etws_cfg_lock);
	etws_config_init_defaults(&g_etws_cfg);
	int cfg_rc = etws_config_load_nvs(&g_etws_cfg);
	etws_config_t cfg_copy = g_etws_cfg;
	oled_meter_set_tz_offset_min(g_etws_cfg.rule.tz_offset_min);
	etws_lock_prefs_init_defaults(&g_lock_prefs);
	int lock_rc = etws_lock_prefs_load(&g_lock_prefs);
	etws_lock_prefs_t lock_copy = g_lock_prefs;
	sdr_mutex_unlock(&g_etws_cfg_lock);
	P("etws: config %s\n", cfg_rc == 0 ? "loaded from NVS" : "using compile-time defaults");
	{
		char lock_sum[192];
		if (etws_lock_prefs_format_summary(&lock_copy, lock_sum, sizeof(lock_sum)) < 0) {
			snprintf(lock_sum, sizeof(lock_sum), "mode=%s", etws_lock_mode_name(lock_copy.mode));
		}
		P("etws: lock_prefs %s (%s)\n",
		  lock_rc == 0 ? "loaded from NVS" :
		  (lock_rc == -ENOENT ? "using defaults" : "corrupt/error, using defaults"),
		  lock_sum);
	}

	radio_arbiter_init(NULL);
	int brc = buzzer_u132_init_esp(CONFIG_ETWS_BUZZER_GPIO, CONFIG_ETWS_BUZZER_MAX_SEC);
	if (brc != 0) {
		P("buzzer: GPIO%d init failed (%d: %s)\n",
		  CONFIG_ETWS_BUZZER_GPIO, brc, etws_strerror(brc));
	} else {
		uint8_t bvol = BUZZER_U132_DEFAULT_VOL;
		uint8_t bsty = (uint8_t)BUZZER_STYLE_CHIME;
		if (etws_buzzer_prefs_load(&bvol, &bsty) == 0) {
			(void)buzzer_u132_set_volume(bvol);
			(void)buzzer_u132_set_style((buzzer_style_t)bsty);
		}
		P("buzzer: vol=%u/10 style=%s\n",
		  (unsigned)buzzer_u132_get_volume(),
		  buzzer_u132_style_name(buzzer_u132_get_style()));
	}
	int btn_rc = etws_button_init_gpio(CONFIG_ETWS_BUTTON_GPIO);
	if (btn_rc != 0) {
		P("button: GPIO%d init failed (%d: %s)\n",
		  CONFIG_ETWS_BUTTON_GPIO, btn_rc, etws_strerror(btn_rc));
	}
	etws_button_init(&g_etws_btn);
#if CONFIG_ETWS_REMOTE_ACK_GPIO >= 0
	int rack_rc = etws_button_init_gpio(CONFIG_ETWS_REMOTE_ACK_GPIO);
	if (rack_rc != 0) {
		P("remote_ack: GPIO%d init failed (%d: %s)\n",
		  CONFIG_ETWS_REMOTE_ACK_GPIO, rack_rc, etws_strerror(rack_rc));
	} else {
		etws_remote_ack_reset(&g_remote_ack_st);
		(void)sdr_atomic_set(&g_remote_ack_pending, 0);
		if (!g_remote_ack_timer) {
			const esp_timer_create_args_t rack_args = {
				.callback = remote_ack_timer_cb,
				.arg = NULL,
				.dispatch_method = ESP_TIMER_TASK,
				.name = "remote_ack",
			};
			if (esp_timer_create(&rack_args, &g_remote_ack_timer) == ESP_OK) {
				(void)esp_timer_start_periodic(g_remote_ack_timer, 20000ULL);
			}
		}
		P("remote_ack: ready on GPIO%d (20ms Core0 timer, active-low from ATOM Lite G32)\n",
		  CONFIG_ETWS_REMOTE_ACK_GPIO);
	}
#endif
#if CONFIG_ETWS_UART_ENABLE
	int urc = etws_uart_init_esp(CONFIG_ETWS_UART_TX_GPIO, (uint32_t)CONFIG_ETWS_UART_BAUD);
	if (urc != 0) {
		P("uart_bridge: GPIO%d init failed (%d: %s)\n",
		  CONFIG_ETWS_UART_TX_GPIO, urc, etws_strerror(urc));
	} else if (CONFIG_ETWS_UART_TX_GPIO >= 0) {
		P("uart_bridge: ready on GPIO%d (%d baud 8N1)\n",
		  CONFIG_ETWS_UART_TX_GPIO, CONFIG_ETWS_UART_BAUD);
	}
#endif

	g_etws_rx = heap_caps_calloc(1, sizeof(*g_etws_rx), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
	if (!g_etws_rx) {
		g_etws_rx = calloc(1, sizeof(*g_etws_rx));
	}
	if (g_etws_rx) {
		const etws_rx_callbacks_t cb = {
			.on_primary_alert = on_etws_primary,
			.on_secondary_update = on_etws_secondary,
			.is_lte_allowed = radio_arbiter_is_lte_allowed_cb,
			.user = NULL,
		};
		etws_rx_init(g_etws_rx, &cb);
	} else {
		P("etws: no memory for rx context\n");
	}

#ifdef CONFIG_ETWS_STANDALONE_WIFI
	g_etws_disp = etws_dispatcher_create(&cfg_copy, etws_transport_esp_default(), oled_status_cb, NULL);
	if (!g_etws_disp) {
		P("etws: API dispatcher create failed (out of memory)\n");
	} else {
		int dsrc = etws_dispatcher_start(g_etws_disp);
		if (dsrc != 0) {
			P("etws: API dispatcher start failed (%d: %s)\n", dsrc, etws_strerror(dsrc));
		}
	}
#else
	(void)cfg_copy;
#endif
	if (xTaskCreatePinnedToCore(etws_btn_task, "etws_btn", 4096, NULL, 2, NULL, SCAN_CORE) != pdPASS) {
		P("etws: button task xTaskCreatePinnedToCore failed (free_int=%u)\n",
		  (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
	}
}

static void scan_task(void *arg)
{
	(void)arg;
	P("cell_scan %s idf %s reset=%d (receive only)\n", build_stamp, IDF_VER, (int)esp_reset_reason());
	int32_t ppb = 0;
	g_stored = board_xtal_load(&ppb) == 0;
	/* The decoders' 27 KB work arena first, while the internal heap is still in one piece. */
	const char *fail_step = "pusch_arena_init";
	int rc = pusch_arena_init();
	board_xtal_watch(ppb, NULL); /* a measured value is stored for the crystal's temperature */
	if (rc == 0) { fail_step = "esp_sdr_set_freq_corr_ppb"; rc = esp_sdr_set_freq_corr_ppb(ppb); }
	if (rc == 0) { fail_step = "esp_sdr_init"; rc = esp_sdr_init(); }
	/* About 21 MHz wide: a 20 MHz cell passes. At 0 (69 MHz) carriers 16 and 32 MHz away fold onto the PBCH. */
	if (rc == 0) { fail_step = "esp_sdr_rx_set_lpf"; rc = esp_sdr_rx_set_lpf(32); }
	if (rc == 0) { fail_step = "esp_sdr_rx_set_gain"; rc = esp_sdr_rx_set_gain(40); }
	if (rc == 0) { fail_step = "scan_init"; rc = scan_init(); }
	g_start_rc = rc;
	if (rc != 0) P("cell_scan: start failed at %s: %d (%s)\n", fail_step, rc, etws_strerror(rc));
	else P("cell_scan: ready; crystal %ld ppb (%s). Commands: help/?, scan [band | from to], autoscan [lock], lock <MHz> [PCI], "
	       "xtal [set <ppb> | clear], timescan, time, etws [lock ...], buzzer, selftest, diag <MHz>\n",
	       (long)ppb, g_stored ? "stored" : "not measured yet");
	oled_meter_init();
	init_etws_subsystems();
#if CONFIG_ETWS_MONITOR_ENABLE
	if (rc == 0) {
		etws_lock_prefs_t prefs;
		sdr_mutex_lock(&g_etws_cfg_lock);
		prefs = g_lock_prefs;
		sdr_mutex_unlock(&g_etws_cfg_lock);

		int32_t fixed_khz = 0;
		int fixed_pci = -1;
		autoscan_boot_action_t action =
			autoscan_resolve_boot_target(true, &prefs, &fixed_khz, &fixed_pci);

		if (action == AUTOSCAN_BOOT_FIXED) {
			if (oled_meter_ready()) {
				char status_msg[48];
				snprintf(status_msg, sizeof(status_msg), "AUTO LOCK %ld.%ldM",
					 (long)(fixed_khz / 1000),
					 (long)((fixed_khz % 1000) / 100));
				oled_meter_splash(ppb, g_stored, status_msg);
			} else {
				P("oled: not detected; starting ETWS headless monitor\n");
			}
			boot_cancel_guard_begin();
			bool cancel = false;
			for (int i = 0; i < 20; i++) {
				if (boot_cancel_check() != BOOT_CANCEL_NONE) { cancel = true; break; }
				sdr_sleep_ms(100);
			}
			boot_cancel_guard_end();
			if (!cancel) {
				P("etws: auto-locking %ld.%ld MHz (pci=%d; press any key for lte> shell)\n",
				  (long)(fixed_khz / 1000),
				  (long)((fixed_khz % 1000) / 100), fixed_pci);
				scan_lock(fixed_khz, fixed_pci, g_stored ? 6 : CS_SHIFTS_WIDE);
				if (oled_meter_ready()) {
					oled_meter_splash(esp_sdr_get_freq_corr_ppb(), g_stored, "SHELL MODE (lte>)");
				}
			} else if (oled_meter_ready()) {
				oled_meter_splash(ppb, g_stored, "SHELL MODE (lte>)");
			}
		} else if (action == AUTOSCAN_BOOT_AUTOSCAN) {
			if (oled_meter_ready()) {
				oled_meter_splash(ppb, g_stored, "AUTO SCAN JP LTE");
			} else {
				P("oled: not detected; starting JP autoscan headless\n");
			}
			boot_cancel_guard_begin();
			boot_cancel_src_t cancel_src = BOOT_CANCEL_NONE;
			for (int i = 0; i < 20; i++) {
				cancel_src = boot_cancel_check();
				if (cancel_src != BOOT_CANCEL_NONE) break;
				sdr_sleep_ms(100);
			}
			if (cancel_src == BOOT_CANCEL_BUTTON) {
				boot_cancel_guard_end();
				boot_lock_fallback_after_button_cancel(&prefs, "skipped");
			} else if (cancel_src == BOOT_CANCEL_CONSOLE) {
				boot_cancel_guard_end();
				P("autoscan: cancelled by user; entering lte> shell\n");
				if (oled_meter_ready()) {
					oled_meter_splash(ppb, g_stored, "SHELL MODE (lte>)");
				}
			} else {
				run_autoscan_flow(true, true);
			}
		} else {
			if (oled_meter_ready()) {
				oled_meter_splash(ppb, g_stored, "SHELL MODE (lte>)");
			}
		}
	}
#else
	if (rc == 0 && oled_meter_ready()) {
		oled_meter_splash(ppb, g_stored, "SHELL MODE (lte>)");
	}
#endif
	if (rc != 0 && oled_meter_ready()) {
		char err_msg[48];
		snprintf(err_msg, sizeof(err_msg), "ERR:%.11s(%d)", fail_step, rc);
		oled_meter_splash(ppb, g_stored, err_msg);
	}
	static const struct lab_shell shell = {build_stamp, no_sim, sim_none, sim_clear, run};
	lab_shell_run(&shell);
}

void app_main(void)
{
	sdr_os_init();
	esp_log_set_vprintf(sdr_console_vprintf);
	if (xTaskCreatePinnedToCore(scan_task, "scan", 16384, NULL, 5, NULL, SCAN_CORE) != pdPASS)
		P("cell_scan: no memory for the task\n");
}
