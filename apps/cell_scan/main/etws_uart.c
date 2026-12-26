/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Dedicated 3.3 V 8N1 UART NDJSON bridge output (default XIAO D6 / GPIO43).
 * Uses cycle-accurate bit-banged TX in IRAM on ESP32-S3 (zero extra IDF component
 * dependencies, zero cumulative baud drift, ~86.8 us IRQ mask per byte at 115200). */
#include "etws_uart.h"

#include <errno.h>
#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "etws_api.h"

#ifdef ESP_PLATFORM
#include "driver/gpio.h"
#include "esp_err.h"
#include "sdr_os.h"
#include "soc/gpio_num.h"
#include "soc/gpio_reg.h"
#include "soc/soc.h"
#else
#include <pthread.h>
#endif

static struct {
	bool ready;
	bool use_esp_gpio;
	int tx_gpio;
	uint32_t baud;
	uint32_t frames_sent;
	etws_uart_hal_t hal;
} g_uart = {
	.tx_gpio = -1,
	.baud = ETWS_UART_DEFAULT_BAUD,
};

#ifdef ESP_PLATFORM
static SDR_MUTEX_DEFINE(g_uart_lock);
static inline void uart_lock(void)   { sdr_mutex_lock(&g_uart_lock); }
static inline void uart_unlock(void) { sdr_mutex_unlock(&g_uart_lock); }

static inline IRAM_ATTR void esp_gpio_fast_set(int gpio_num, int level)
{
	if (gpio_num < 32) {
		uint32_t mask = 1U << (unsigned)gpio_num;
		REG_WRITE(level ? GPIO_OUT_W1TS_REG : GPIO_OUT_W1TC_REG, mask);
	} else {
		uint32_t mask = 1U << (unsigned)(gpio_num - 32);
		REG_WRITE(level ? GPIO_OUT1_W1TS_REG : GPIO_OUT1_W1TC_REG, mask);
	}
}

static IRAM_ATTR __attribute__((noinline)) void tx_byte_esp(int gpio_num, uint8_t byte, const uint32_t bit_offsets[10])
{
	/* 10-bit 8N1 frame: bit 0 = start (0), bits 1..8 = data LSB-first, bit 9 = stop (1). */
	uint32_t frame = ((uint32_t)byte << 1) | (1U << 9);
	sdr_irq_state_t irq = sdr_irq_mask();
	uint32_t t0 = sdr_cycles32();
	for (uint32_t b = 0; b < 10U; b++) {
		__asm__ __volatile__("" : "+r"(b));
		esp_gpio_fast_set(gpio_num, (int)((frame >> b) & 1U));
		sdr_wait_cycle(t0 + bit_offsets[b]);
	}
	sdr_irq_restore(irq);
}

int etws_uart_init_esp(int tx_gpio, uint32_t baud)
{
	uart_lock();
	g_uart.ready = false;
	g_uart.use_esp_gpio = false;
	g_uart.tx_gpio = -1;
	memset(&g_uart.hal, 0, sizeof(g_uart.hal));

	if (tx_gpio < 0) {
		uart_unlock();
		return 0;
	}
	if (tx_gpio > 48 || baud < 9600U || baud > 460800U) {
		uart_unlock();
		return -EINVAL;
	}

	/* Drive idle HIGH before enabling output direction so no spurious start bit is emitted. */
	esp_gpio_fast_set(tx_gpio, 1);
	(void)gpio_set_level((gpio_num_t)tx_gpio, 1);

	gpio_config_t cfg = {
		.pin_bit_mask = (1ULL << (unsigned)tx_gpio),
		.mode = GPIO_MODE_OUTPUT,
		.pull_up_en = GPIO_PULLUP_ENABLE,
		.pull_down_en = GPIO_PULLDOWN_DISABLE,
		.intr_type = GPIO_INTR_DISABLE,
	};
	if (gpio_config(&cfg) != ESP_OK) {
		uart_unlock();
		return -EIO;
	}
	esp_gpio_fast_set(tx_gpio, 1);

	g_uart.tx_gpio = tx_gpio;
	g_uart.baud = baud;
	g_uart.use_esp_gpio = true;
	g_uart.frames_sent = 0U;
	g_uart.ready = true;
	uart_unlock();
	return 0;
}
#else
static pthread_mutex_t g_uart_lock = PTHREAD_MUTEX_INITIALIZER;
static inline void uart_lock(void)   { (void)pthread_mutex_lock(&g_uart_lock); }
static inline void uart_unlock(void) { (void)pthread_mutex_unlock(&g_uart_lock); }
#endif

static void tx_byte_hal(const etws_uart_hal_t *hal, uint8_t byte, uint32_t baud)
{
	uint32_t frame = ((uint32_t)byte << 1) | (1U << 9);
	uint32_t t0 = hal->get_cycles ? hal->get_cycles(hal->ctx) : 0U;
	for (uint32_t b = 0; b < 10U; b++) {
		hal->set_level((int)((frame >> b) & 1U), hal->ctx);
		uint32_t offset = (uint32_t)(((uint64_t)(b + 1U) * 240000000ULL + (baud / 2U)) / baud);
		if (hal->wait_cycles) {
			hal->wait_cycles(t0 + offset, hal->ctx);
		}
	}
}

int etws_uart_init_hal(const etws_uart_hal_t *hal, uint32_t baud)
{
	if (!hal || !hal->set_level || baud < 9600U || baud > 460800U) {
		return -EINVAL;
	}
	uart_lock();
	g_uart.hal = *hal;
	g_uart.use_esp_gpio = false;
	g_uart.tx_gpio = ETWS_UART_DEFAULT_TX_GPIO;
	g_uart.baud = baud;
	g_uart.frames_sent = 0U;
	g_uart.ready = true;
	g_uart.hal.set_level(1, g_uart.hal.ctx); /* UART idle HIGH */
	uart_unlock();
	return 0;
}

void etws_uart_deinit(void)
{
	uart_lock();
#ifdef ESP_PLATFORM
	if (g_uart.ready && g_uart.use_esp_gpio && g_uart.tx_gpio >= 0) {
		esp_gpio_fast_set(g_uart.tx_gpio, 1);
	}
#endif
	g_uart.ready = false;
	g_uart.use_esp_gpio = false;
	g_uart.tx_gpio = -1;
	memset(&g_uart.hal, 0, sizeof(g_uart.hal));
	uart_unlock();
}

bool etws_uart_is_ready(void)
{
	uart_lock();
	bool r = g_uart.ready;
	uart_unlock();
	return r;
}

uint32_t etws_uart_frames_sent(void)
{
	uart_lock();
	uint32_t c = g_uart.frames_sent;
	uart_unlock();
	return c;
}

int etws_uart_tx_gpio(void)
{
	uart_lock();
	int p = g_uart.tx_gpio;
	uart_unlock();
	return p;
}

uint32_t etws_uart_baud(void)
{
	uart_lock();
	uint32_t b = g_uart.baud;
	uart_unlock();
	return b;
}

int etws_uart_format_alert(const etws_alert_t *alert, const char *event,
			   char *out, size_t out_cap)
{
	if (!alert || !out || out_cap == 0U) return -EINVAL;
	const char *ev = (event && event[0] != '\0') ? event : (alert->has_secondary ? "secondary" : "primary");

	char esc_text[ETWS_TEXT_MAX * 2U];
	int erc = etws_json_escape_string(alert->text_utf8, esc_text, sizeof(esc_text));
	if (erc < 0) return erc;

	char esc_ev[32];
	erc = etws_json_escape_string(ev, esc_ev, sizeof(esc_ev));
	if (erc < 0) return erc;

	int n = snprintf(out, out_cap,
			 "{\"etws\":true,\"event\":\"%s\",\"category\":\"%s\","
			 "\"msg_id\":\"0x%04X\",\"serial\":\"0x%04X\","
			 "\"test\":%s,\"simulated\":%s,\"text\":\"%s\"}\n",
			 esc_ev,
			 etws_category_name(alert->category),
			 (unsigned)alert->message_id,
			 (unsigned)alert->serial_number,
			 alert->is_test ? "true" : "false",
			 alert->simulated ? "true" : "false",
			 esc_text);
	if (n < 0 || (size_t)n >= out_cap) return -ENOSPC;
	return n;
}

int etws_uart_format_ctrl(const char *event, int64_t uptime_ms,
			  char *out, size_t out_cap)
{
	if (!event || event[0] == '\0' || !out || out_cap == 0U) return -EINVAL;

	char esc_ev[32];
	int erc = etws_json_escape_string(event, esc_ev, sizeof(esc_ev));
	if (erc < 0) return erc;

	int n = snprintf(out, out_cap,
			 "{\"etws\":false,\"event\":\"%s\",\"uptime_ms\":%" PRId64 "}\n",
			 esc_ev, uptime_ms);
	if (n < 0 || (size_t)n >= out_cap) return -ENOSPC;
	return n;
}

int etws_uart_write_bytes(const uint8_t *data, size_t len)
{
	if (!data && len > 0U) return -EINVAL;

	uart_lock();
	if (!g_uart.ready) {
		uart_unlock();
		return -ENODEV;
	}
	if (len == 0U) {
		uart_unlock();
		return 0;
	}
	uint32_t baud = g_uart.baud;
#ifdef ESP_PLATFORM
	if (g_uart.use_esp_gpio) {
		int pin = g_uart.tx_gpio;
		uint32_t bit_offsets[10];
		for (uint32_t b = 0; b < 10U; b++) {
			bit_offsets[b] = (uint32_t)(((uint64_t)(b + 1U) * 240000000ULL + (baud / 2U)) / baud);
		}
		for (size_t i = 0; i < len; i++) {
			tx_byte_esp(pin, data[i], bit_offsets);
		}
		esp_gpio_fast_set(pin, 1);
		g_uart.frames_sent++;
		uart_unlock();
		return 0;
	}
#endif
	if (g_uart.hal.set_level) {
		for (size_t i = 0; i < len; i++) {
			tx_byte_hal(&g_uart.hal, data[i], baud);
		}
		g_uart.hal.set_level(1, g_uart.hal.ctx);
		g_uart.frames_sent++;
		uart_unlock();
		return 0;
	}
	uart_unlock();
	return -ENODEV;
}

int etws_uart_send_alert(const etws_alert_t *alert, const char *event)
{
	char *buf = malloc(ETWS_UART_LINE_MAX);
	if (!buf) return -ENOMEM;
	int n = etws_uart_format_alert(alert, event, buf, ETWS_UART_LINE_MAX);
	int rc = (n >= 0) ? etws_uart_write_bytes((const uint8_t *)buf, (size_t)n) : n;
	free(buf);
	return rc;
}

int etws_uart_send_ctrl(const char *event, int64_t uptime_ms)
{
	char buf[160];
	int n = etws_uart_format_ctrl(event, uptime_ms, buf, sizeof(buf));
	if (n < 0) return n;
	return etws_uart_write_bytes((const uint8_t *)buf, (size_t)n);
}
