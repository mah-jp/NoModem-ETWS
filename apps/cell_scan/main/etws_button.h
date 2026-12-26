/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Debounced active-low BOOT button (GPIO0) handler for ETWS ack (short) & sim trigger (long). */
#ifndef ETWS_BUTTON_H_
#define ETWS_BUTTON_H_

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define ETWS_BTN_DEFAULT_GPIO       0
#define ETWS_BTN_DEBOUNCE_MS        40
#define ETWS_BTN_SHORT_MAX_MS       1000
#define ETWS_BTN_LONG_MIN_MS        2000
#define ETWS_BTN_POST_LONG_GUARD_MS 1500

typedef enum {
	ETWS_BTN_NONE = 0,
	ETWS_BTN_SHORT,
	ETWS_BTN_LONG,
} etws_button_event_t;

typedef struct {
	bool initialized;
	bool stable_pressed;
	bool raw_pressed;
	bool long_fired;
	bool suppress_release;
	int64_t raw_change_ms;
	int64_t press_start_ms;
	int64_t ignore_until_ms;
} etws_button_t;

void etws_button_init(etws_button_t *btn);
etws_button_event_t etws_button_poll(etws_button_t *btn, bool level_low, int64_t now_ms);

typedef struct {
	bool seen_high;
	uint8_t low_streak;
	bool latched;
} etws_remote_ack_t;

void etws_remote_ack_reset(etws_remote_ack_t *st);
bool etws_remote_ack_step(etws_remote_ack_t *st, bool level_low, bool suppressed);

#ifdef ESP_PLATFORM
int etws_button_init_gpio(int gpio_num);
bool etws_button_read_gpio(int gpio_num);
#endif

#ifdef __cplusplus
}
#endif

#endif /* ETWS_BUTTON_H_ */
