/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Modified by Masahiko Ohkubo (mah-jp) on 2026-12-25: added perceptual 1..10 volume scaling
 * (mild default 3/10), original copyright-clean ascending quartal alert chimes, style switching,
 * and 1-shot preview playback. */
/* M5STACK-U132 Passive Buzzer non-blocking pattern engine and ESP32-S3 LEDC backend. */
#include "buzzer_u132.h"

#include <errno.h>
#include <stddef.h>
#include <string.h>

#ifdef ESP_PLATFORM
#include "sdkconfig.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_err.h"
#include "esp_timer.h"
#include "sdr_os.h"
#else
#include <pthread.h>
#endif

typedef struct {
	uint32_t freq_hz;       /* 0 = OFF (forced LOW) */
	uint32_t duty_permille; /* nominal 0..500 before volume scaling */
	uint32_t duration_ms;
} buzzer_step_t;

/* Perceptual 10-step volume curve mapped to PWM duty (permille of full period, max 50% square wave).
 * Index 0 unused; 1 = 0.5% softest, 3 = 2.5% mild indoor default, 10 = 50% full output. */
static const uint32_t k_vol_duty_permille[BUZZER_U132_MAX_VOL + 1U] = {
	0U, 5U, 12U, 25U, 45U, 75U, 120U, 185U, 275U, 380U, 500U,
};

/* Original ascending quartal alert chime (A5-D6-E6-A6 -> whole-step up B5-E6-F#6-B6).
 * Avoids the harsh 4 kHz resonance shriek and is musically distinct from NHK's chime. */
static const buzzer_step_t k_pat_eq_chime[] = {
	{  880U, 500U,  70U }, /* A5 */
	{ 1175U, 500U,  70U }, /* D6 */
	{ 1319U, 500U,  70U }, /* E6 */
	{ 1760U, 500U, 150U }, /* A6 */
	{    0U,   0U,  60U },
	{  988U, 500U,  70U }, /* B5 */
	{ 1319U, 500U,  70U }, /* E6 */
	{ 1480U, 500U,  70U }, /* F#6 */
	{ 1976U, 500U, 190U }, /* B6 */
	{    0U,   0U, 380U },
};

/* Original urgent ascending quartal chime for combined earthquake + tsunami alerts
 * (C6-F6-G6-C7 -> whole-step up D6-G6-A6-D7). */
static const buzzer_step_t k_pat_eqtsunami_chime[] = {
	{ 1047U, 500U,  60U }, /* C6 */
	{ 1397U, 500U,  60U }, /* F6 */
	{ 1568U, 500U,  60U }, /* G6 */
	{ 2093U, 500U, 140U }, /* C7 */
	{    0U,   0U,  50U },
	{ 1175U, 500U,  60U }, /* D6 */
	{ 1568U, 500U,  60U }, /* G6 */
	{ 1760U, 500U,  60U }, /* A6 */
	{ 2349U, 500U, 170U }, /* D7 */
	{    0U,   0U, 280U },
};

static const buzzer_step_t k_pat_earthquake_beep[] = {
	{ 4000U, 500U, 250U },
	{    0U,   0U, 150U },
};

static const buzzer_step_t k_pat_tsunami[] = {
	{ 3500U, 500U, 300U },
	{ 2800U, 500U, 300U },
	{    0U,   0U, 150U },
};

static const buzzer_step_t k_pat_jalert[] = {
	{ 4000U, 500U, 150U },
	{    0U,   0U, 100U },
	{ 4000U, 500U, 150U },
	{    0U,   0U, 100U },
	{ 4000U, 500U, 150U },
	{    0U,   0U, 250U },
};

static const buzzer_step_t k_pat_test[] = {
	{ 2000U, 500U, 120U },
	{    0U,   0U, 120U },
	{ 2000U, 500U, 120U },
};

/* Gentle scan cues (musical pitches well below 4 kHz resonance, half alarm duty, 20 ms aligned). */
static const buzzer_step_t k_pat_scan_start[] = {
	{ 1568U, 250U,  60U }, /* G6: soft crisp "Pi!" */
};

static const buzzer_step_t k_pat_scan_done[] = {
	{ 1568U, 250U,  60U }, /* G6: soft "Pi!" */
	{    0U,   0U,  60U }, /* brief silence */
	{ 2093U, 250U,  80U }, /* C7: gentle bright "Pi!" */
};

static struct {
	bool initialized;
	buzzer_hal_t hal;
	uint32_t max_ms;
	uint8_t volume;
	buzzer_style_t style;

	bool active;
	bool oneshot;
	const buzzer_step_t *steps;
	size_t step_count;
	size_t step_idx;
	uint32_t step_elapsed_ms;
	uint32_t total_elapsed_ms;

	uint32_t cur_freq_hz;
	uint32_t cur_duty_permille;
	bool cur_tone_on;
} g_buz;

#ifdef ESP_PLATFORM
static SDR_MUTEX_DEFINE(g_buz_mutex);
static inline void buz_lock(void)   { sdr_mutex_lock(&g_buz_mutex); }
static inline void buz_unlock(void) { sdr_mutex_unlock(&g_buz_mutex); }
#else
static pthread_mutex_t g_buz_mutex = PTHREAD_MUTEX_INITIALIZER;
static inline void buz_lock(void)   { (void)pthread_mutex_lock(&g_buz_mutex); }
static inline void buz_unlock(void) { (void)pthread_mutex_unlock(&g_buz_mutex); }
#endif

static uint32_t scale_duty_unlocked(uint32_t nominal_permille)
{
	if (nominal_permille == 0U) return 0U;
	uint8_t vol = g_buz.volume;
	if (vol < BUZZER_U132_MIN_VOL) vol = BUZZER_U132_DEFAULT_VOL;
	if (vol > BUZZER_U132_MAX_VOL) vol = BUZZER_U132_MAX_VOL;
	uint32_t target = k_vol_duty_permille[vol];
	uint32_t scaled = (nominal_permille * target + 250U) / 500U;
	if (scaled == 0U) scaled = 1U;
	if (scaled > 500U) scaled = 500U;
	return scaled;
}

static void apply_step_unlocked(const buzzer_step_t *s)
{
	if (!s || s->freq_hz == 0U || s->duty_permille == 0U) {
		if (g_buz.cur_tone_on || g_buz.cur_freq_hz != 0U) {
			if (g_buz.hal.pwm_stop_low) {
				g_buz.hal.pwm_stop_low(g_buz.hal.ctx);
			}
		}
		g_buz.cur_tone_on = false;
		g_buz.cur_freq_hz = 0U;
		g_buz.cur_duty_permille = 0U;
	} else {
		uint32_t duty = scale_duty_unlocked(s->duty_permille);
		if (!g_buz.cur_tone_on ||
		    g_buz.cur_freq_hz != s->freq_hz ||
		    g_buz.cur_duty_permille != duty) {
			if (g_buz.hal.pwm_set) {
				g_buz.hal.pwm_set(s->freq_hz, duty, g_buz.hal.ctx);
			}
		}
		g_buz.cur_tone_on = true;
		g_buz.cur_freq_hz = s->freq_hz;
		g_buz.cur_duty_permille = duty;
	}
}

static void stop_low_unlocked(void)
{
	g_buz.active = false;
	g_buz.oneshot = false;
	g_buz.steps = NULL;
	g_buz.step_count = 0U;
	g_buz.step_idx = 0U;
	g_buz.step_elapsed_ms = 0U;
	g_buz.cur_tone_on = false;
	g_buz.cur_freq_hz = 0U;
	g_buz.cur_duty_permille = 0U;
	if (g_buz.hal.pwm_stop_low) {
		g_buz.hal.pwm_stop_low(g_buz.hal.ctx);
	}
}

#ifdef ESP_PLATFORM
#define U132_LEDC_MODE    LEDC_LOW_SPEED_MODE
#define U132_LEDC_TIMER   LEDC_TIMER_0
#define U132_LEDC_CHANNEL LEDC_CHANNEL_0
#define U132_LEDC_RES     LEDC_TIMER_10_BIT
#define U132_LEDC_MAX_DUTY 1023U
#define U132_TICK_MS      20U

static int g_esp_gpio = -1;
static esp_timer_handle_t g_esp_timer;

static void esp_hal_pwm_stop_low(void *ctx)
{
	int gpio = ctx ? *(const int *)ctx : BUZZER_U132_DEFAULT_GPIO;
	(void)ledc_stop(U132_LEDC_MODE, U132_LEDC_CHANNEL, 0);
	if (gpio >= 0) {
		(void)gpio_set_level((gpio_num_t)gpio, 0);
	}
}

static void esp_hal_pwm_set(uint32_t freq_hz, uint32_t duty_permille, void *ctx)
{
	(void)ctx;
	if (freq_hz == 0U || duty_permille == 0U) {
		esp_hal_pwm_stop_low(ctx);
		return;
	}
	if (duty_permille > 500U) duty_permille = 500U;
	uint32_t duty = (U132_LEDC_MAX_DUTY * duty_permille) / 1000U;
	if (duty == 0U) duty = 1U;
	if (ledc_set_freq(U132_LEDC_MODE, U132_LEDC_TIMER, freq_hz) == ESP_OK) {
		(void)ledc_set_duty(U132_LEDC_MODE, U132_LEDC_CHANNEL, duty);
		(void)ledc_update_duty(U132_LEDC_MODE, U132_LEDC_CHANNEL);
	}
}

static void esp_buzzer_timer_cb(void *arg)
{
	(void)arg;
	buzzer_u132_tick_ms(U132_TICK_MS);
}

int buzzer_u132_init_esp(int gpio_num, uint32_t max_sec)
{
	if (gpio_num < 0) gpio_num = BUZZER_U132_DEFAULT_GPIO;
	if (gpio_num > 48) return -EINVAL;
	g_esp_gpio = gpio_num;

	/* Ensure SIG pin starts strictly LOW with pull-down before LEDC attaches (passive buzzer safety).
	 * Avoid gpio_config() prior to ledc_channel_config() to prevent IDF v6.1 esp_gpio_reserve warning. */
	(void)gpio_set_level((gpio_num_t)gpio_num, 0);
	(void)gpio_pulldown_en((gpio_num_t)gpio_num);
	(void)gpio_pullup_dis((gpio_num_t)gpio_num);

	ledc_timer_config_t tcfg = {
		.speed_mode = U132_LEDC_MODE,
		.duty_resolution = U132_LEDC_RES,
		.timer_num = U132_LEDC_TIMER,
		.freq_hz = 4000,
		.clk_cfg = LEDC_AUTO_CLK,
	};
	esp_err_t err = ledc_timer_config(&tcfg);
	if (err != ESP_OK) return -EIO;

	ledc_channel_config_t ccfg = {
		.gpio_num = gpio_num,
		.speed_mode = U132_LEDC_MODE,
		.channel = U132_LEDC_CHANNEL,
		.intr_type = LEDC_INTR_DISABLE,
		.timer_sel = U132_LEDC_TIMER,
		.duty = 0,
		.hpoint = 0,
		.flags.output_invert = 0,
	};
	err = ledc_channel_config(&ccfg);
	if (err != ESP_OK) return -EIO;
	(void)ledc_stop(U132_LEDC_MODE, U132_LEDC_CHANNEL, 0);

	buzzer_hal_t hal = {
		.pwm_set = esp_hal_pwm_set,
		.pwm_stop_low = esp_hal_pwm_stop_low,
		.ctx = &g_esp_gpio,
	};
	buzzer_u132_init(&hal, max_sec);

	if (!g_esp_timer) {
		const esp_timer_create_args_t args = {
			.callback = esp_buzzer_timer_cb,
			.arg = NULL,
			.dispatch_method = ESP_TIMER_TASK,
			.name = "u132_buz",
		};
		err = esp_timer_create(&args, &g_esp_timer);
		if (err == ESP_OK) {
			(void)esp_timer_start_periodic(g_esp_timer, (uint64_t)U132_TICK_MS * 1000ULL);
		}
	}
	return 0;
}
#endif /* ESP_PLATFORM */

void buzzer_u132_init(const buzzer_hal_t *hal, uint32_t max_sec)
{
	buz_lock();
	memset(&g_buz, 0, sizeof(g_buz));
	if (hal) {
		g_buz.hal = *hal;
	}
	if (max_sec == 0U) max_sec = BUZZER_U132_DEFAULT_MAX_SEC;
	g_buz.max_ms = (max_sec > UINT32_MAX / 1000U) ? UINT32_MAX : (max_sec * 1000U);
#if defined(ESP_PLATFORM) && defined(CONFIG_ETWS_BUZZER_DEFAULT_VOL)
	{
		int dv = CONFIG_ETWS_BUZZER_DEFAULT_VOL;
		if (dv < (int)BUZZER_U132_MIN_VOL) dv = (int)BUZZER_U132_MIN_VOL;
		if (dv > (int)BUZZER_U132_MAX_VOL) dv = (int)BUZZER_U132_MAX_VOL;
		g_buz.volume = (uint8_t)dv;
	}
#else
	g_buz.volume = BUZZER_U132_DEFAULT_VOL;
#endif
	g_buz.style = BUZZER_STYLE_CHIME;
	g_buz.initialized = true;
	stop_low_unlocked();
	buz_unlock();
}

int buzzer_u132_set_volume(uint8_t vol)
{
	if (vol < BUZZER_U132_MIN_VOL || vol > BUZZER_U132_MAX_VOL) {
		return -EINVAL;
	}
	buz_lock();
	g_buz.volume = vol;
	if (g_buz.initialized && g_buz.active && g_buz.steps && g_buz.step_idx < g_buz.step_count) {
		apply_step_unlocked(&g_buz.steps[g_buz.step_idx]);
	}
	buz_unlock();
	return 0;
}

uint8_t buzzer_u132_get_volume(void)
{
	buz_lock();
	uint8_t v = g_buz.volume;
	if (v < BUZZER_U132_MIN_VOL || v > BUZZER_U132_MAX_VOL) v = BUZZER_U132_DEFAULT_VOL;
	buz_unlock();
	return v;
}

int buzzer_u132_set_style(buzzer_style_t style)
{
	if (style != BUZZER_STYLE_CHIME && style != BUZZER_STYLE_BEEP) {
		return -EINVAL;
	}
	buz_lock();
	g_buz.style = style;
	buz_unlock();
	return 0;
}

buzzer_style_t buzzer_u132_get_style(void)
{
	buz_lock();
	buzzer_style_t s = g_buz.style;
	buz_unlock();
	return s;
}

const char *buzzer_u132_style_name(buzzer_style_t style)
{
	return (style == BUZZER_STYLE_BEEP) ? "beep" : "chime";
}

static void start_pattern_unlocked(const buzzer_step_t *pat, size_t count, bool oneshot)
{
	g_buz.active = true;
	g_buz.oneshot = oneshot;
	g_buz.steps = pat;
	g_buz.step_count = count;
	g_buz.step_idx = 0U;
	g_buz.step_elapsed_ms = 0U;
	g_buz.total_elapsed_ms = 0U;
	g_buz.cur_tone_on = false;
	g_buz.cur_freq_hz = 0U;
	g_buz.cur_duty_permille = 0U;
	apply_step_unlocked(&pat[0]);
}

int buzzer_u132_preview(const char *preset)
{
	if (!preset) return -EINVAL;
	const buzzer_step_t *pat = NULL;
	size_t count = 0U;

	if (!strcmp(preset, "chime") || !strcmp(preset, "eq")) {
		pat = k_pat_eq_chime;
		count = sizeof(k_pat_eq_chime) / sizeof(k_pat_eq_chime[0]);
	} else if (!strcmp(preset, "eqtsunami")) {
		pat = k_pat_eqtsunami_chime;
		count = sizeof(k_pat_eqtsunami_chime) / sizeof(k_pat_eqtsunami_chime[0]);
	} else if (!strcmp(preset, "beep")) {
		pat = k_pat_earthquake_beep;
		count = sizeof(k_pat_earthquake_beep) / sizeof(k_pat_earthquake_beep[0]);
	} else if (!strcmp(preset, "tsunami")) {
		pat = k_pat_tsunami;
		count = sizeof(k_pat_tsunami) / sizeof(k_pat_tsunami[0]);
	} else if (!strcmp(preset, "jalert")) {
		pat = k_pat_jalert;
		count = sizeof(k_pat_jalert) / sizeof(k_pat_jalert[0]);
	} else if (!strcmp(preset, "test")) {
		pat = k_pat_test;
		count = sizeof(k_pat_test) / sizeof(k_pat_test[0]);
	} else if (!strcmp(preset, "scan_start")) {
		pat = k_pat_scan_start;
		count = sizeof(k_pat_scan_start) / sizeof(k_pat_scan_start[0]);
	} else if (!strcmp(preset, "scan_done")) {
		pat = k_pat_scan_done;
		count = sizeof(k_pat_scan_done) / sizeof(k_pat_scan_done[0]);
	} else {
		return -EINVAL;
	}

	buz_lock();
	if (!g_buz.initialized) {
		buz_unlock();
		return -ENODEV;
	}
	start_pattern_unlocked(pat, count, true);
	buz_unlock();
	return 0;
}

int buzzer_u132_play_cue(buzzer_cue_t cue)
{
	const buzzer_step_t *pat = NULL;
	size_t count = 0U;

	switch (cue) {
	case BUZZER_CUE_SCAN_START:
		pat = k_pat_scan_start;
		count = sizeof(k_pat_scan_start) / sizeof(k_pat_scan_start[0]);
		break;
	case BUZZER_CUE_SCAN_DONE:
		pat = k_pat_scan_done;
		count = sizeof(k_pat_scan_done) / sizeof(k_pat_scan_done[0]);
		break;
	default:
		return -EINVAL;
	}

	buz_lock();
	if (!g_buz.initialized) {
		buz_unlock();
		return -ENODEV;
	}
	if (g_buz.active && !g_buz.oneshot) {
		buz_unlock();
		return -EBUSY;
	}
	start_pattern_unlocked(pat, count, true);
	buz_unlock();
	return 0;
}

void buzzer_u132_deinit(void)
{
#ifdef ESP_PLATFORM
	if (g_esp_timer) {
		(void)esp_timer_stop(g_esp_timer);
		(void)esp_timer_delete(g_esp_timer);
		g_esp_timer = NULL;
	}
#endif
	buz_lock();
	if (g_buz.initialized) {
		stop_low_unlocked();
		g_buz.initialized = false;
	}
	buz_unlock();
}

void buzzer_u132_trigger(etws_category_t cat, bool is_test)
{
	buz_lock();
	if (!g_buz.initialized) {
		buz_unlock();
		return;
	}

	const buzzer_step_t *pat = k_pat_jalert;
	size_t count = sizeof(k_pat_jalert) / sizeof(k_pat_jalert[0]);
	bool oneshot = false;

	if (is_test || cat == ETWS_CAT_TEST) {
		pat = k_pat_test;
		count = sizeof(k_pat_test) / sizeof(k_pat_test[0]);
		oneshot = true;
	} else if (cat == ETWS_CAT_EARTHQUAKE_TSUNAMI) {
		if (g_buz.style == BUZZER_STYLE_CHIME) {
			pat = k_pat_eqtsunami_chime;
			count = sizeof(k_pat_eqtsunami_chime) / sizeof(k_pat_eqtsunami_chime[0]);
		} else {
			pat = k_pat_earthquake_beep;
			count = sizeof(k_pat_earthquake_beep) / sizeof(k_pat_earthquake_beep[0]);
		}
	} else if (cat == ETWS_CAT_EARTHQUAKE) {
		if (g_buz.style == BUZZER_STYLE_CHIME) {
			pat = k_pat_eq_chime;
			count = sizeof(k_pat_eq_chime) / sizeof(k_pat_eq_chime[0]);
		} else {
			pat = k_pat_earthquake_beep;
			count = sizeof(k_pat_earthquake_beep) / sizeof(k_pat_earthquake_beep[0]);
		}
	} else if (cat == ETWS_CAT_TSUNAMI) {
		pat = k_pat_tsunami;
		count = sizeof(k_pat_tsunami) / sizeof(k_pat_tsunami[0]);
	}

	start_pattern_unlocked(pat, count, oneshot);
	buz_unlock();
}

void buzzer_u132_tick_ms(uint32_t elapsed_ms)
{
	if (elapsed_ms == 0U) return;

	buz_lock();
	if (!g_buz.initialized || !g_buz.active || !g_buz.steps || g_buz.step_count == 0U) {
		buz_unlock();
		return;
	}

	if (elapsed_ms > UINT32_MAX - g_buz.total_elapsed_ms) {
		g_buz.total_elapsed_ms = UINT32_MAX;
	} else {
		g_buz.total_elapsed_ms += elapsed_ms;
	}

	if (!g_buz.oneshot && g_buz.total_elapsed_ms >= g_buz.max_ms) {
		stop_low_unlocked();
		buz_unlock();
		return;
	}

	uint32_t rem = elapsed_ms;
	while (rem > 0U && g_buz.active) {
		const buzzer_step_t *cur = &g_buz.steps[g_buz.step_idx];
		uint32_t left = (cur->duration_ms > g_buz.step_elapsed_ms)
					? (cur->duration_ms - g_buz.step_elapsed_ms)
					: 0U;
		if (rem < left) {
			g_buz.step_elapsed_ms += rem;
			rem = 0U;
		} else {
			rem -= left;
			g_buz.step_elapsed_ms = 0U;
			g_buz.step_idx++;
			if (g_buz.step_idx >= g_buz.step_count) {
				if (g_buz.oneshot) {
					stop_low_unlocked();
					break;
				}
				g_buz.step_idx = 0U;
			}
			apply_step_unlocked(&g_buz.steps[g_buz.step_idx]);
		}
	}
	buz_unlock();
}

void buzzer_u132_mute(void)
{
	buz_lock();
	if (g_buz.initialized) {
		stop_low_unlocked();
	}
	buz_unlock();
}

bool buzzer_u132_is_active(void)
{
	buz_lock();
	bool a = g_buz.initialized && g_buz.active;
	buz_unlock();
	return a;
}

uint32_t buzzer_u132_elapsed_ms(void)
{
	buz_lock();
	uint32_t ms = g_buz.initialized ? g_buz.total_elapsed_ms : 0U;
	buz_unlock();
	return ms;
}
