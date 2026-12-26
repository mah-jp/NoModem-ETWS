/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Debounced active-low GPIO0 BOOT button state machine and ESP-IDF GPIO helper. */
#include "etws_button.h"

#include <errno.h>
#include <string.h>

#ifdef ESP_PLATFORM
#include "driver/gpio.h"
#include "esp_err.h"

int etws_button_init_gpio(int gpio_num)
{
	if (gpio_num < 0) gpio_num = ETWS_BTN_DEFAULT_GPIO;
	if (gpio_num > 48) return -EINVAL;
	gpio_config_t cfg = {
		.pin_bit_mask = (1ULL << gpio_num),
		.mode = GPIO_MODE_INPUT,
		.pull_up_en = GPIO_PULLUP_ENABLE,
		.pull_down_en = GPIO_PULLDOWN_DISABLE,
		.intr_type = GPIO_INTR_DISABLE,
	};
	return (gpio_config(&cfg) == ESP_OK) ? 0 : -EIO;
}

bool etws_button_read_gpio(int gpio_num)
{
	if (gpio_num < 0) gpio_num = ETWS_BTN_DEFAULT_GPIO;
	if (gpio_num > 48) return false;
	return gpio_get_level((gpio_num_t)gpio_num) == 0;
}
#endif /* ESP_PLATFORM */

void etws_button_init(etws_button_t *btn)
{
	if (!btn) return;
	memset(btn, 0, sizeof(*btn));
	btn->initialized = true;
}

etws_button_event_t etws_button_poll(etws_button_t *btn, bool level_low, int64_t now_ms)
{
	if (!btn) return ETWS_BTN_NONE;
	if (!btn->initialized) {
		etws_button_init(btn);
		btn->raw_pressed = level_low;
		btn->stable_pressed = level_low;
		btn->raw_change_ms = now_ms;
		if (level_low) btn->press_start_ms = now_ms;
		return ETWS_BTN_NONE;
	}

	if (level_low != btn->raw_pressed) {
		btn->raw_pressed = level_low;
		btn->raw_change_ms = now_ms;
	}

	if ((now_ms - btn->raw_change_ms) >= ETWS_BTN_DEBOUNCE_MS &&
	    btn->stable_pressed != btn->raw_pressed) {
		btn->stable_pressed = btn->raw_pressed;
		if (btn->stable_pressed) {
			btn->press_start_ms = now_ms;
			btn->long_fired = false;
			btn->suppress_release = (btn->ignore_until_ms > 0 && now_ms < btn->ignore_until_ms);
		} else {
			int64_t held_ms = now_ms - btn->press_start_ms;
			if (btn->long_fired) {
				btn->ignore_until_ms = now_ms + ETWS_BTN_POST_LONG_GUARD_MS;
				btn->suppress_release = false;
				return ETWS_BTN_NONE;
			}
			bool suppressed = btn->suppress_release ||
					  (btn->ignore_until_ms > 0 && now_ms < btn->ignore_until_ms);
			btn->suppress_release = false;
			if (!suppressed && held_ms >= 0 && held_ms < ETWS_BTN_SHORT_MAX_MS) {
				return ETWS_BTN_SHORT;
			}
			return ETWS_BTN_NONE;
		}
	}

	if (btn->stable_pressed && !btn->long_fired &&
	    (now_ms - btn->press_start_ms) >= ETWS_BTN_LONG_MIN_MS) {
		btn->long_fired = true;
		btn->ignore_until_ms = now_ms + ETWS_BTN_POST_LONG_GUARD_MS;
		return ETWS_BTN_LONG;
	}

	return ETWS_BTN_NONE;
}

void etws_remote_ack_reset(etws_remote_ack_t *st)
{
	if (!st) return;
	memset(st, 0, sizeof(*st));
}

bool etws_remote_ack_step(etws_remote_ack_t *st, bool level_low, bool suppressed)
{
	if (!st) return false;
	if (suppressed) {
		st->low_streak = 0;
		if (!level_low) {
			st->seen_high = true;
			st->latched = false;
		} else {
			st->latched = true;
		}
		return false;
	}
	if (!level_low) {
		st->seen_high = true;
		st->low_streak = 0;
		st->latched = false;
		return false;
	}
	if (!st->seen_high || st->latched) return false;
	if (st->low_streak < 255U) st->low_streak++;
	if (st->low_streak >= 2U) {
		st->latched = true;
		return true;
	}
	return false;
}
