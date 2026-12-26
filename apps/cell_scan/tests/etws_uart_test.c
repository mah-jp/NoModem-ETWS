/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Host unit test for etws_uart: verifies 8N1 cycle-accurate bit timing via an independent
 * asynchronous UART sampler, idle-HIGH guarantee, framing integrity, and NDJSON payloads. */
#include <errno.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "etws_decode.h"
#include "etws_uart.h"
#include "test_assert.h"

#define CPU_HZ 240000000ULL
#define MAX_EVENTS 131072U

typedef struct {
	uint64_t cycle;
	int level;
} pin_event_t;

typedef struct {
	uint64_t now;
	int current_level;
	pin_event_t events[MAX_EVENTS];
	size_t count;
} mock_uart_t;

static void mock_set_level(int level, void *ctx)
{
	mock_uart_t *m = (mock_uart_t *)ctx;
	m->current_level = level ? 1 : 0;
	TEST_CHECK(m->count < MAX_EVENTS);
	m->events[m->count].cycle = m->now;
	m->events[m->count].level = m->current_level;
	m->count++;
}

static uint32_t mock_get_cycles(void *ctx)
{
	mock_uart_t *m = (mock_uart_t *)ctx;
	return (uint32_t)m->now;
}

static void mock_wait_cycles(uint32_t target_cycles, void *ctx)
{
	mock_uart_t *m = (mock_uart_t *)ctx;
	uint32_t cur = (uint32_t)m->now;
	uint32_t delta = target_cycles - cur;
	TEST_CHECK(delta < CPU_HZ); /* sanity: never wraps backwards */
	m->now += delta;
}

static int sample_at(const mock_uart_t *m, uint64_t cycle)
{
	int level = 1;
	for (size_t i = 0; i < m->count; i++) {
		if (m->events[i].cycle <= cycle) {
			level = m->events[i].level;
		} else {
			break;
		}
	}
	return level;
}

/* Independent asynchronous 8N1 decoder sampling start (+0.5 bit), data (+1.5..+8.5), stop (+9.5). */
static size_t decode_8n1(const mock_uart_t *m, uint32_t baud, uint8_t *out, size_t out_cap)
{
	double bit_cycles = (double)CPU_HZ / (double)baud;
	size_t pos = 0;
	size_t idx = 0;
	int prev_level = 1;

	while (idx < m->count) {
		/* Find falling edge (idle HIGH -> start bit LOW). */
		if (prev_level == 1 && m->events[idx].level == 0) {
			uint64_t start_cyc = m->events[idx].cycle;
			uint64_t mid_start = start_cyc + (uint64_t)(bit_cycles * 0.5);
			TEST_EQ_INT(sample_at(m, mid_start), 0);

			uint8_t byte = 0;
			for (int b = 0; b < 8; b++) {
				uint64_t mid_bit = start_cyc + (uint64_t)(bit_cycles * (1.5 + (double)b));
				if (sample_at(m, mid_bit)) {
					byte |= (uint8_t)(1U << (unsigned)b);
				}
			}

			uint64_t mid_stop = start_cyc + (uint64_t)(bit_cycles * 9.5);
			TEST_EQ_INT(sample_at(m, mid_stop), 1); /* framing check: stop bit MUST be HIGH */

			TEST_CHECK(pos < out_cap);
			out[pos++] = byte;

			uint64_t frame_end = start_cyc + (uint64_t)(bit_cycles * 9.9);
			while (idx < m->count && m->events[idx].cycle < frame_end) {
				prev_level = m->events[idx].level;
				idx++;
			}
			continue;
		}
		prev_level = m->events[idx].level;
		idx++;
	}
	return pos;
}

static void test_uart_waveforms_and_ndjson(void)
{
	static mock_uart_t mock;
	memset(&mock, 0, sizeof(mock));
	mock.current_level = -1;

	etws_uart_hal_t hal = {
		.set_level = mock_set_level,
		.wait_cycles = mock_wait_cycles,
		.get_cycles = mock_get_cycles,
		.ctx = &mock,
	};

	/* Before init, send must fail cleanly. */
	etws_uart_deinit();
	TEST_CHECK(!etws_uart_is_ready());
	TEST_CHECK(etws_uart_send_ctrl("ping", 10) < 0);

	/* Invalid baud rejected. */
	TEST_CHECK(etws_uart_init_hal(&hal, 1200U) < 0);

	TEST_EQ_INT(etws_uart_init_hal(&hal, 115200U), 0);
	TEST_CHECK(etws_uart_is_ready());
	TEST_EQ_INT(etws_uart_tx_gpio(), ETWS_UART_DEFAULT_TX_GPIO);
	TEST_EQ_U32(etws_uart_baud(), 115200U);
	TEST_CHECK(mock.count == 1 && mock.events[0].level == 1); /* Idle HIGH immediately after init */

	/* 1. Primary alert */
	etws_alert_t pri = {
		.message_id = 0x1100U,
		.serial_number = 0x4001U,
		.category = ETWS_CAT_EARTHQUAKE,
		.warning_type_code = 0U,
		.has_primary = true,
		.has_secondary = false,
		.is_test = false,
		.simulated = true,
	};
	char exp_pri[ETWS_UART_LINE_MAX];
	int n_pri = etws_uart_format_alert(&pri, "primary", exp_pri, sizeof(exp_pri));
	TEST_CHECK(n_pri > 0);
	TEST_EQ_STR(exp_pri,
		    "{\"etws\":true,\"event\":\"primary\",\"category\":\"EARTHQUAKE\","
		    "\"msg_id\":\"0x1100\",\"serial\":\"0x4001\","
		    "\"test\":false,\"simulated\":true,\"text\":\"\"}\n");

	mock.count = 0;
	mock.now = 0;
	TEST_EQ_INT(etws_uart_send_alert(&pri, "primary"), 0);
	uint8_t dec[ETWS_UART_LINE_MAX];
	size_t dlen = decode_8n1(&mock, 115200U, dec, sizeof(dec));
	TEST_EQ_U32((uint32_t)dlen, (uint32_t)n_pri);
	TEST_CHECK(memcmp(dec, exp_pri, dlen) == 0);
	TEST_EQ_INT(mock.current_level, 1);

	/* 2. Secondary alert with Japanese UTF-8, quotes, backslash, and newline */
	etws_alert_t sec = pri;
	sec.has_secondary = true;
	snprintf(sec.text_utf8, sizeof(sec.text_utf8),
		 "緊急地震速報 \"テスト\"\n強震\\注意");
	char exp_sec[ETWS_UART_LINE_MAX];
	int n_sec = etws_uart_format_alert(&sec, "secondary", exp_sec, sizeof(exp_sec));
	TEST_CHECK(n_sec > 0);
	TEST_CONTAINS(exp_sec, "\\\"テスト\\\"\\n強震\\\\注意");
	TEST_EQ_INT(exp_sec[n_sec - 1], '\n');

	mock.count = 0;
	mock.now = 50000; /* arbitrary non-zero cycle offset */
	TEST_EQ_INT(etws_uart_send_alert(&sec, "secondary"), 0);
	dlen = decode_8n1(&mock, 115200U, dec, sizeof(dec));
	TEST_EQ_U32((uint32_t)dlen, (uint32_t)n_sec);
	TEST_CHECK(memcmp(dec, exp_sec, dlen) == 0);
	TEST_EQ_INT(mock.current_level, 1);

	/* 3. Control frames: ack & ping */
	char exp_ack[160];
	int n_ack = etws_uart_format_ctrl("ack", 123456, exp_ack, sizeof(exp_ack));
	TEST_CHECK(n_ack > 0);
	TEST_EQ_STR(exp_ack, "{\"etws\":false,\"event\":\"ack\",\"uptime_ms\":123456}\n");

	mock.count = 0;
	mock.now = 0xFFFFFF00ULL; /* exercise 32-bit CCOUNT wraparound! */
	TEST_EQ_INT(etws_uart_send_ctrl("ack", 123456), 0);
	dlen = decode_8n1(&mock, 115200U, dec, sizeof(dec));
	TEST_EQ_U32((uint32_t)dlen, (uint32_t)n_ack);
	TEST_CHECK(memcmp(dec, exp_ack, dlen) == 0);
	TEST_EQ_INT(mock.current_level, 1);

	char exp_ping[160];
	int n_ping = etws_uart_format_ctrl("ping", 99, exp_ping, sizeof(exp_ping));
	TEST_CHECK(n_ping > 0);
	TEST_EQ_STR(exp_ping, "{\"etws\":false,\"event\":\"ping\",\"uptime_ms\":99}\n");

	mock.count = 0;
	mock.now = 0;
	TEST_EQ_INT(etws_uart_send_ctrl("ping", 99), 0);
	dlen = decode_8n1(&mock, 115200U, dec, sizeof(dec));
	TEST_EQ_U32((uint32_t)dlen, (uint32_t)n_ping);
	TEST_CHECK(memcmp(dec, exp_ping, dlen) == 0);
	TEST_EQ_INT(mock.current_level, 1);

	char exp_hb[160];
	int n_hb = etws_uart_format_ctrl("hb", 1234, exp_hb, sizeof(exp_hb));
	TEST_CHECK(n_hb > 0);
	TEST_EQ_STR(exp_hb, "{\"etws\":false,\"event\":\"hb\",\"uptime_ms\":1234}\n");

	mock.count = 0;
	mock.now = 0;
	TEST_EQ_INT(etws_uart_send_ctrl("hb", 1234), 0);
	dlen = decode_8n1(&mock, 115200U, dec, sizeof(dec));
	TEST_EQ_U32((uint32_t)dlen, (uint32_t)n_hb);
	TEST_CHECK(memcmp(dec, exp_hb, dlen) == 0);
	TEST_EQ_INT(mock.current_level, 1);

	TEST_EQ_U32(etws_uart_frames_sent(), 5U);

	/* 4. Buffer too small / NULL checks */
	char tiny[16];
	TEST_CHECK(etws_uart_format_alert(&sec, "secondary", tiny, sizeof(tiny)) < 0);
	TEST_CHECK(etws_uart_format_ctrl(NULL, 0, exp_ping, sizeof(exp_ping)) < 0);
	TEST_CHECK(etws_uart_format_alert(NULL, "primary", exp_pri, sizeof(exp_pri)) < 0);

	etws_uart_deinit();
	TEST_CHECK(!etws_uart_is_ready());
}

static void test_uart_bauds_invalid_and_overflow(void)
{
	static mock_uart_t mock;
	memset(&mock, 0, sizeof(mock));
	mock.current_level = -1;

	etws_uart_hal_t hal = {
		.set_level = mock_set_level,
		.wait_cycles = mock_wait_cycles,
		.get_cycles = mock_get_cycles,
		.ctx = &mock,
	};

	/* Invalid HAL & baud boundaries */
	etws_uart_hal_t bad_hal = hal;
	bad_hal.set_level = NULL;
	TEST_EQ_INT(etws_uart_init_hal(NULL, 115200U), -EINVAL);
	TEST_EQ_INT(etws_uart_init_hal(&bad_hal, 115200U), -EINVAL);
	TEST_EQ_INT(etws_uart_init_hal(&hal, 9599U), -EINVAL);
	TEST_EQ_INT(etws_uart_init_hal(&hal, 460801U), -EINVAL);
	TEST_CHECK(!etws_uart_is_ready());

	/* 9600 and 460800 baud 8N1 waveform round-trips */
	const uint32_t bauds[] = {9600U, 460800U};
	for (size_t i = 0; i < sizeof(bauds) / sizeof(bauds[0]); i++) {
		memset(&mock, 0, sizeof(mock));
		mock.current_level = -1;
		TEST_EQ_INT(etws_uart_init_hal(&hal, bauds[i]), 0);
		TEST_EQ_U32(etws_uart_baud(), bauds[i]);

		/* NULL data with len > 0 -> -EINVAL; zero-length write -> 0 */
		TEST_EQ_INT(etws_uart_write_bytes(NULL, 4U), -EINVAL);
		const uint8_t dummy[1] = {'A'};
		TEST_EQ_INT(etws_uart_write_bytes(dummy, 0U), 0);

		etws_alert_t alert = {
			.message_id = 0x1102U,
			.serial_number = (uint16_t)(0x4100U + i),
			.category = ETWS_CAT_EARTHQUAKE_TSUNAMI,
			.has_primary = true,
			.has_secondary = true,
			.simulated = false,
		};
		snprintf(alert.text_utf8, sizeof(alert.text_utf8), "TSUNAMI BAUD %u", (unsigned)bauds[i]);
		char exp[ETWS_UART_LINE_MAX];
		int n_exp = etws_uart_format_alert(&alert, "secondary", exp, sizeof(exp));
		TEST_CHECK(n_exp > 0);

		mock.count = 0;
		mock.now = 0xFFFFFF80ULL;
		TEST_EQ_INT(etws_uart_send_alert(&alert, "secondary"), 0);
		uint8_t dec[ETWS_UART_LINE_MAX];
		size_t dlen = decode_8n1(&mock, bauds[i], dec, sizeof(dec));
		TEST_EQ_U32((uint32_t)dlen, (uint32_t)n_exp);
		TEST_CHECK(memcmp(dec, exp, dlen) == 0);
		TEST_EQ_INT(mock.current_level, 1);
	}

	/* Overflow -ENOSPC in etws_uart_send_alert when escaped JSON exceeds ETWS_UART_LINE_MAX (1024) */
	etws_alert_t big = {
		.message_id = 0x1100U,
		.serial_number = 0x4999U,
		.category = ETWS_CAT_EARTHQUAKE,
		.has_primary = true,
		.has_secondary = true,
	};
	memset(big.text_utf8, '"', sizeof(big.text_utf8) - 1U);
	big.text_utf8[sizeof(big.text_utf8) - 1U] = '\0';
	uint32_t before_frames = etws_uart_frames_sent();
	TEST_EQ_INT(etws_uart_send_alert(&big, "secondary"), -ENOSPC);
	TEST_EQ_U32(etws_uart_frames_sent(), before_frames);

	/* NULL alert in send_alert -> -EINVAL */
	TEST_EQ_INT(etws_uart_send_alert(NULL, "primary"), -EINVAL);

	etws_uart_deinit();
	TEST_CHECK(!etws_uart_is_ready());
}

int main(void)
{
	test_uart_waveforms_and_ndjson();
	test_uart_bauds_invalid_and_overflow();
	printf("ETWS UART 8N1 waveform, wraparound, UTF-8 NDJSON escaping, and ctrl checks passed\n");
	return 0;
}
