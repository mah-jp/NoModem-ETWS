/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Dedicated 3.3 V 8N1 UART NDJSON bridge output (default XIAO D6 / GPIO43)
 * for forwarding ETWS alert events to an external Wi-Fi bridge (e.g. M5Stack ATOM Lite)
 * or auxiliary monitor (e.g. M5Stack Core 2). */
#ifndef ETWS_UART_H_
#define ETWS_UART_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "etws_decode.h"

#ifdef __cplusplus
extern "C" {
#endif

#define ETWS_UART_DEFAULT_TX_GPIO 43
#define ETWS_UART_DEFAULT_BAUD    115200U
#define ETWS_UART_LINE_MAX        1024U

typedef struct {
	void (*set_level)(int level, void *ctx);
	void (*wait_cycles)(uint32_t target_cycles, void *ctx);
	uint32_t (*get_cycles)(void *ctx);
	void *ctx;
} etws_uart_hal_t;

/* Initialize UART output using an injectable HAL (primarily for host unit tests). */
int etws_uart_init_hal(const etws_uart_hal_t *hal, uint32_t baud);

#ifdef ESP_PLATFORM
/* Initialize UART TX on ESP32-S3 GPIO (tx_gpio < 0 disables output cleanly). */
int etws_uart_init_esp(int tx_gpio, uint32_t baud);
#endif

/* Shutdown/disable UART output. */
void etws_uart_deinit(void);

bool etws_uart_is_ready(void);
uint32_t etws_uart_frames_sent(void);
int etws_uart_tx_gpio(void);
uint32_t etws_uart_baud(void);

/* Format a single-line LF-terminated NDJSON alert message.
 * event: e.g. "primary" or "secondary".
 * Returns bytes written (excluding NUL), or negative errno. */
int etws_uart_format_alert(const etws_alert_t *alert, const char *event,
			   char *out, size_t out_cap);

/* Format a single-line LF-terminated NDJSON control message (e.g. "ack", "ping").
 * Returns bytes written (excluding NUL), or negative errno. */
int etws_uart_format_ctrl(const char *event, int64_t uptime_ms,
			  char *out, size_t out_cap);

/* Transmit raw bytes as 8N1 frames if ready. Returns 0 on success or negative errno. */
int etws_uart_write_bytes(const uint8_t *data, size_t len);

/* Format and transmit an alert/control NDJSON line. Returns 0 or negative errno. */
int etws_uart_send_alert(const etws_alert_t *alert, const char *event);
int etws_uart_send_ctrl(const char *event, int64_t uptime_ms);

#ifdef __cplusplus
}
#endif

#endif /* ETWS_UART_H_ */
