/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Modified by Masahiko Ohkubo (mah-jp) on 2026-12-25: added volume (1..10, mild default 3),
 * original ascending chime melody style, and 1-shot preview API. */
/* M5STACK-U132 Passive Buzzer Driver (LEDC PWM on ESP32-S3 GPIO4/D3, injectable HAL for host tests). */
#ifndef BUZZER_U132_H_
#define BUZZER_U132_H_

#include <stdbool.h>
#include <stdint.h>

#include "etws_decode.h"

#ifdef __cplusplus
extern "C" {
#endif

#define BUZZER_U132_DEFAULT_GPIO     4
#define BUZZER_U132_DEFAULT_MAX_SEC  30U
#define BUZZER_U132_DEFAULT_VOL      3U
#define BUZZER_U132_MIN_VOL          1U
#define BUZZER_U132_MAX_VOL          10U

typedef enum {
	BUZZER_STYLE_CHIME = 0,
	BUZZER_STYLE_BEEP  = 1,
} buzzer_style_t;

typedef enum {
	BUZZER_CUE_SCAN_START = 0, /* Gentle single "Pi!" */
	BUZZER_CUE_SCAN_DONE  = 1, /* Gentle double "Pi! Pi!" */
} buzzer_cue_t;

typedef struct {
	void (*pwm_set)(uint32_t freq_hz, uint32_t duty_permille, void *ctx);
	void (*pwm_stop_low)(void *ctx);
	void *ctx;
} buzzer_hal_t;

void buzzer_u132_init(const buzzer_hal_t *hal, uint32_t max_sec);
void buzzer_u132_deinit(void);

#ifdef ESP_PLATFORM
int buzzer_u132_init_esp(int gpio_num, uint32_t max_sec);
#endif

int buzzer_u132_set_volume(uint8_t vol);
uint8_t buzzer_u132_get_volume(void);

int buzzer_u132_set_style(buzzer_style_t style);
buzzer_style_t buzzer_u132_get_style(void);
const char *buzzer_u132_style_name(buzzer_style_t style);

/* Play a 1-shot audition of preset ("chime", "eqtsunami", "beep", "tsunami", "jalert", "test", "scan_start", "scan_done"). */
int buzzer_u132_preview(const char *preset);

/* Play a short, gentle 1-shot notification cue (returns -EBUSY if a continuous alert is active). */
int buzzer_u132_play_cue(buzzer_cue_t cue);

void buzzer_u132_trigger(etws_category_t cat, bool is_test);
void buzzer_u132_tick_ms(uint32_t elapsed_ms);
void buzzer_u132_mute(void);
bool buzzer_u132_is_active(void);
uint32_t buzzer_u132_elapsed_ms(void);

#ifdef __cplusplus
}
#endif

#endif /* BUZZER_U132_H_ */
