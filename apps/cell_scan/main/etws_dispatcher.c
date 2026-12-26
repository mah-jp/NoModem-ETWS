/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Non-blocking asynchronous ETWS Web API dispatcher with SIB10 grace window,
 * rule evaluation, radio-arbiter Wi-Fi handoff, and bounded retries. */
#ifndef _POSIX_C_SOURCE
#define _POSIX_C_SOURCE 200809L
#endif

#include "etws_dispatcher.h"

#include <errno.h>
#include <stdlib.h>
#include <string.h>

#include "etws_rx.h"
#include "radio_arbiter.h"

#ifdef ESP_PLATFORM
#include "sdkconfig.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "sdr_os.h"
#else
#include <pthread.h>
#include <time.h>
#endif

typedef struct {
	bool         used;
	bool         bypass_rules;
	etws_alert_t alert;
	int64_t      ready_mono_ms;
	uint64_t     seq;
} dispatch_slot_t;

struct etws_dispatcher {
	etws_config_t cfg;
	const etws_http_transport_t *transport;
	etws_api_status_cb_t status_cb;
	void *status_user;

	dispatch_slot_t queue[ETWS_DISPATCH_QUEUE_CAP];
	uint64_t next_seq;
	bool running;
	bool stop_requested;
	bool worker_busy;
	bool worker_exited;

	int64_t last_dispatch_unix_ms;
	int64_t last_dispatch_mono_ms;
	bool has_last_dispatch_id;
	uint16_t last_dispatch_msg_id;
	uint16_t last_dispatch_serial;
	bool last_dispatch_had_secondary;
	etws_dispatcher_stats_t stats;

#ifdef ESP_PLATFORM
	sdr_mutex_t lock;
	SemaphoreHandle_t wake_sem;
	StaticSemaphore_t wake_sem_buf;
	SemaphoreHandle_t idle_sem;
	StaticSemaphore_t idle_sem_buf;
	TaskHandle_t task;
#else
	pthread_mutex_t lock;
	pthread_cond_t wake_cond;
	pthread_cond_t idle_cond;
	pthread_t thread;
	bool thread_started;
#endif
};

static inline int64_t disp_mono_ms(void)
{
#ifdef ESP_PLATFORM
	return esp_timer_get_time() / 1000;
#else
	struct timespec ts;
	if (clock_gettime(CLOCK_MONOTONIC, &ts) != 0) return 0;
	return (int64_t)ts.tv_sec * 1000 + (int64_t)(ts.tv_nsec / 1000000L);
#endif
}

static inline void disp_lock(etws_dispatcher_t *d)
{
#ifdef ESP_PLATFORM
	sdr_mutex_lock(&d->lock);
#else
	(void)pthread_mutex_lock(&d->lock);
#endif
}

static inline void disp_unlock(etws_dispatcher_t *d)
{
#ifdef ESP_PLATFORM
	sdr_mutex_unlock(&d->lock);
#else
	(void)pthread_mutex_unlock(&d->lock);
#endif
}

static inline void disp_signal_wake(etws_dispatcher_t *d)
{
#ifdef ESP_PLATFORM
	if (d->wake_sem) (void)xSemaphoreGive(d->wake_sem);
#else
	(void)pthread_cond_signal(&d->wake_cond);
#endif
}

static inline void disp_signal_idle(etws_dispatcher_t *d)
{
#ifdef ESP_PLATFORM
	if (d->idle_sem) (void)xSemaphoreGive(d->idle_sem);
#else
	(void)pthread_cond_broadcast(&d->idle_cond);
#endif
}

static void emit_status(etws_dispatcher_t *d, const char *status)
{
	etws_api_status_cb_t cb = NULL;
	void *user = NULL;

	disp_lock(d);
	size_t n = strnlen(status, sizeof(d->stats.last_status) - 1U);
	memcpy(d->stats.last_status, status, n);
	d->stats.last_status[n] = '\0';
	cb = d->status_cb;
	user = d->status_user;
	disp_unlock(d);

	if (cb) {
		cb(status, user);
	}
}

static size_t queue_used_count_locked(const etws_dispatcher_t *d)
{
	size_t c = 0;
	for (size_t i = 0; i < ETWS_DISPATCH_QUEUE_CAP; i++) {
		if (d->queue[i].used) c++;
	}
	return c;
}

static void interruptible_sleep_ms(etws_dispatcher_t *d, uint32_t ms)
{
	int64_t deadline = disp_mono_ms() + (int64_t)ms;
	disp_lock(d);
	while (!d->stop_requested) {
		int64_t rem = deadline - disp_mono_ms();
		if (rem <= 0) break;
#ifdef ESP_PLATFORM
		disp_unlock(d);
		TickType_t ticks = pdMS_TO_TICKS((uint32_t)rem);
		if (ticks == 0) ticks = 1;
		(void)xSemaphoreTake(d->wake_sem, ticks);
		disp_lock(d);
#else
		struct timespec ts;
		(void)clock_gettime(CLOCK_MONOTONIC, &ts);
		int64_t add_ns = rem * 1000000LL;
		ts.tv_sec += (time_t)(add_ns / 1000000000LL);
		ts.tv_nsec += (long)(add_ns % 1000000000LL);
		if (ts.tv_nsec >= 1000000000L) {
			ts.tv_sec += 1;
			ts.tv_nsec -= 1000000000L;
		}
		(void)pthread_cond_timedwait(&d->wake_cond, &d->lock, &ts);
#endif
	}
	disp_unlock(d);
}

static void process_item(etws_dispatcher_t *d, const dispatch_slot_t *item)
{
	etws_config_t cfg;
	int64_t last_unix_ms;
	int64_t last_mono_ms;
	bool has_last_id;
	uint16_t last_msg_id;
	uint16_t last_serial;
	bool last_had_secondary;
	const etws_http_transport_t *transport;

	disp_lock(d);
	cfg = d->cfg;
	last_unix_ms = d->last_dispatch_unix_ms;
	last_mono_ms = d->last_dispatch_mono_ms;
	has_last_id = d->has_last_dispatch_id;
	last_msg_id = d->last_dispatch_msg_id;
	last_serial = d->last_dispatch_serial;
	last_had_secondary = d->last_dispatch_had_secondary;
	transport = d->transport;
	disp_unlock(d);

	int64_t now_unix_ms = etws_clock_now_unix_ms();
	bool clock_valid = etws_clock_is_valid();
	int64_t now_mono = disp_mono_ms();

	if (!item->bypass_rules) {
		if (!cfg.api_enabled) {
			disp_lock(d);
			d->stats.skipped_count++;
			d->stats.last_rule_decision = ETWS_RULE_SKIP_DISABLED;
			disp_unlock(d);
			emit_status(d, "API:SKIP");
			return;
		}

		const bool same_alert_upgrade =
			has_last_id && item->alert.has_secondary && !last_had_secondary &&
			item->alert.message_id == last_msg_id &&
			item->alert.serial_number == last_serial;
		if (same_alert_upgrade && strstr(cfg.payload_tpl, "{{text}}") == NULL) {
			/* Primary already succeeded and payload omits {{text}}; keep API:OK intact. */
			disp_lock(d);
			d->stats.skipped_count++;
			d->stats.last_rule_decision = ETWS_RULE_SKIP_COOLDOWN;
			disp_unlock(d);
			return;
		}

		etws_rule_decision_t dec = etws_rule_eval(&cfg.rule, &item->alert,
							  now_unix_ms, clock_valid,
							  same_alert_upgrade ? 0 : last_unix_ms);
		if (dec == ETWS_RULE_ALLOW && !same_alert_upgrade && !clock_valid &&
		    cfg.rule.cooldown_sec > 0U && last_mono_ms > 0) {
			int64_t cooldown_ms = (int64_t)cfg.rule.cooldown_sec * 1000;
			if (now_mono >= last_mono_ms && (now_mono - last_mono_ms) < cooldown_ms) {
				dec = ETWS_RULE_SKIP_COOLDOWN;
			}
		}

		if (dec != ETWS_RULE_ALLOW) {
			disp_lock(d);
			d->stats.skipped_count++;
			d->stats.last_rule_decision = dec;
			disp_unlock(d);
			emit_status(d, "API:SKIP");
			return;
		}
	}

	disp_lock(d);
	d->stats.last_rule_decision = ETWS_RULE_ALLOW;
	disp_unlock(d);

	if (!transport || !transport->send) {
		disp_lock(d);
		d->stats.sent_err_count++;
		d->stats.last_err = -EINVAL;
		disp_unlock(d);
		emit_status(d, "API:ERR");
		return;
	}

	emit_status(d, "API:SEND");

	uint32_t retries = cfg.max_retries > ETWS_CFG_MAX_RETRIES_CAP ?
			   ETWS_CFG_MAX_RETRIES_CAP : cfg.max_retries;
	uint32_t max_attempts = 1U + retries;
	int final_rc = -EIO;
	etws_http_resp_t resp;
	memset(&resp, 0, sizeof(resp));

	for (uint32_t attempt = 0; attempt < max_attempts; attempt++) {
		disp_lock(d);
		bool stopping = d->stop_requested;
		disp_unlock(d);
		if (stopping) {
			final_rc = -ECANCELED;
			break;
		}

		int wrc = radio_arbiter_acquire_wifi(cfg.wifi_ssid, cfg.wifi_pass, cfg.wifi_timeout_ms);
		if (wrc == 0) {
			memset(&resp, 0, sizeof(resp));
			final_rc = etws_api_execute(&cfg, &item->alert, transport, &resp);
			/* Always release Wi-Fi and resume LTE RX before any retry backoff sleep. */
			(void)radio_arbiter_release_wifi();
		} else {
			final_rc = wrc;
		}

		if (final_rc == 0) {
			break;
		}

		if (attempt + 1U < max_attempts) {
			interruptible_sleep_ms(d, 500U * (attempt + 1U));
		}
	}

	if (final_rc == 0) {
		disp_lock(d);
		d->stats.sent_ok_count++;
		d->stats.last_http_status = resp.status_code;
		d->stats.last_err = 0;
		d->last_dispatch_unix_ms = etws_clock_is_valid() ? etws_clock_now_unix_ms() : now_unix_ms;
		d->last_dispatch_mono_ms = disp_mono_ms();
		d->has_last_dispatch_id = true;
		d->last_dispatch_msg_id = item->alert.message_id;
		d->last_dispatch_serial = item->alert.serial_number;
		d->last_dispatch_had_secondary = item->alert.has_secondary;
		disp_unlock(d);
		emit_status(d, "API:OK");
	} else {
		disp_lock(d);
		d->stats.sent_err_count++;
		d->stats.last_http_status = resp.status_code;
		d->stats.last_err = final_rc;
		disp_unlock(d);
		emit_status(d, "API:ERR");
	}
}

static void worker_loop(etws_dispatcher_t *d)
{
	disp_lock(d);
	for (;;) {
		if (d->stop_requested && queue_used_count_locked(d) == 0) {
			break;
		}

		int64_t now = disp_mono_ms();
		int ready_idx = -1;
		int64_t earliest_deadline = 0;
		bool has_future = false;

		for (int i = 0; i < (int)ETWS_DISPATCH_QUEUE_CAP; i++) {
			if (!d->queue[i].used) continue;
			if (d->queue[i].ready_mono_ms <= now) {
				if (ready_idx < 0 || d->queue[i].seq < d->queue[ready_idx].seq) {
					ready_idx = i;
				}
			} else if (!has_future || d->queue[i].ready_mono_ms < earliest_deadline) {
				earliest_deadline = d->queue[i].ready_mono_ms;
				has_future = true;
			}
		}

		if (ready_idx >= 0) {
			dispatch_slot_t item = d->queue[ready_idx];
			d->queue[ready_idx].used = false;
			d->worker_busy = true;
			disp_unlock(d);

			process_item(d, &item);

			disp_lock(d);
			d->worker_busy = false;
			if (queue_used_count_locked(d) == 0) {
				disp_signal_idle(d);
			}
			continue;
		}

		if (d->stop_requested) {
			break;
		}

		if (has_future) {
			int64_t wait_ms = earliest_deadline - now;
			if (wait_ms < 1) wait_ms = 1;
#ifdef ESP_PLATFORM
			disp_unlock(d);
			TickType_t ticks = pdMS_TO_TICKS((uint32_t)wait_ms);
			if (ticks == 0) ticks = 1;
			(void)xSemaphoreTake(d->wake_sem, ticks);
			disp_lock(d);
#else
			struct timespec ts;
			(void)clock_gettime(CLOCK_MONOTONIC, &ts);
			int64_t add_ns = wait_ms * 1000000LL;
			ts.tv_sec += (time_t)(add_ns / 1000000000LL);
			ts.tv_nsec += (long)(add_ns % 1000000000LL);
			if (ts.tv_nsec >= 1000000000L) {
				ts.tv_sec += 1;
				ts.tv_nsec -= 1000000000L;
			}
			(void)pthread_cond_timedwait(&d->wake_cond, &d->lock, &ts);
#endif
		} else {
			disp_signal_idle(d);
#ifdef ESP_PLATFORM
			disp_unlock(d);
			(void)xSemaphoreTake(d->wake_sem, portMAX_DELAY);
			disp_lock(d);
#else
			(void)pthread_cond_wait(&d->wake_cond, &d->lock);
#endif
		}
	}

	d->worker_busy = false;
	d->worker_exited = true;
	disp_signal_idle(d);
	disp_unlock(d);
}

#ifdef ESP_PLATFORM
static void esp_worker_task(void *arg)
{
	etws_dispatcher_t *d = (etws_dispatcher_t *)arg;
	worker_loop(d);
	vTaskDelete(NULL);
}
#else
static void *posix_worker_thread(void *arg)
{
	etws_dispatcher_t *d = (etws_dispatcher_t *)arg;
	worker_loop(d);
	return NULL;
}
#endif

etws_dispatcher_t *etws_dispatcher_create(const etws_config_t *cfg,
					  const etws_http_transport_t *transport,
					  etws_api_status_cb_t status_cb,
					  void *status_user)
{
	etws_dispatcher_t *d = calloc(1, sizeof(*d));
	if (!d) return NULL;

	if (cfg) {
		d->cfg = *cfg;
		etws_config_sanitize(&d->cfg);
	} else {
		etws_config_init_defaults(&d->cfg);
	}
#ifdef ESP_PLATFORM
	d->transport = transport ? transport : etws_transport_esp_default();
	d->wake_sem = xSemaphoreCreateBinaryStatic(&d->wake_sem_buf);
	d->idle_sem = xSemaphoreCreateBinaryStatic(&d->idle_sem_buf);
#else
	d->transport = transport;
	pthread_condattr_t cattr;
	(void)pthread_condattr_init(&cattr);
	(void)pthread_condattr_setclock(&cattr, CLOCK_MONOTONIC);
	(void)pthread_mutex_init(&d->lock, NULL);
	(void)pthread_cond_init(&d->wake_cond, &cattr);
	(void)pthread_cond_init(&d->idle_cond, &cattr);
	(void)pthread_condattr_destroy(&cattr);
#endif
	d->status_cb = status_cb;
	d->status_user = status_user;
	return d;
}

void etws_dispatcher_destroy(etws_dispatcher_t *disp)
{
	if (!disp) return;
	etws_dispatcher_stop(disp);
#ifndef ESP_PLATFORM
	(void)pthread_cond_destroy(&disp->wake_cond);
	(void)pthread_cond_destroy(&disp->idle_cond);
	(void)pthread_mutex_destroy(&disp->lock);
#endif
	free(disp);
}

int etws_dispatcher_start(etws_dispatcher_t *disp)
{
	if (!disp) return -EINVAL;
	disp_lock(disp);
	if (disp->running) {
		disp_unlock(disp);
		return 0;
	}
	disp->stop_requested = false;
	disp->worker_exited = false;
	disp->running = true;
	disp_unlock(disp);

#ifdef ESP_PLATFORM
#if CONFIG_ETWS_API_HTTPS_ENABLE
	const uint32_t stack_bytes = 8192U;
#else
	const uint32_t stack_bytes = 6144U;
#endif
	BaseType_t ok = xTaskCreatePinnedToCore(esp_worker_task, "etws_api",
						stack_bytes, disp, 4,
						&disp->task, 0);
	if (ok != pdPASS) {
		disp_lock(disp);
		disp->running = false;
		disp_unlock(disp);
		return -ENOMEM;
	}
#else
	int rc = pthread_create(&disp->thread, NULL, posix_worker_thread, disp);
	if (rc != 0) {
		disp_lock(disp);
		disp->running = false;
		disp_unlock(disp);
		return -rc;
	}
	disp->thread_started = true;
#endif
	return 0;
}

void etws_dispatcher_stop(etws_dispatcher_t *disp)
{
	if (!disp) return;

	disp_lock(disp);
	if (!disp->running) {
		disp_unlock(disp);
		return;
	}
	disp->stop_requested = true;
	disp_signal_wake(disp);
	disp_unlock(disp);

#ifdef ESP_PLATFORM
	int64_t deadline = disp_mono_ms() + 10000;
	for (;;) {
		disp_lock(disp);
		bool done = disp->worker_exited;
		disp_unlock(disp);
		if (done || disp_mono_ms() >= deadline) break;
		vTaskDelay(pdMS_TO_TICKS(10));
	}
	disp->task = NULL;
#else
	if (disp->thread_started) {
		(void)pthread_join(disp->thread, NULL);
		disp->thread_started = false;
	}
#endif

	disp_lock(disp);
	disp->running = false;
	disp_unlock(disp);
}

void etws_dispatcher_update_config(etws_dispatcher_t *disp, const etws_config_t *cfg)
{
	if (!disp || !cfg) return;
	disp_lock(disp);
	disp->cfg = *cfg;
	etws_config_sanitize(&disp->cfg);
	disp_unlock(disp);
}

void etws_dispatcher_get_config(etws_dispatcher_t *disp, etws_config_t *out)
{
	if (!disp || !out) return;
	disp_lock(disp);
	*out = disp->cfg;
	disp_unlock(disp);
}

static int enqueue_internal(etws_dispatcher_t *disp, const etws_alert_t *alert,
			    uint32_t delay_ms, bool bypass_rules)
{
	if (!disp || !alert) return -EINVAL;

	disp_lock(disp);
	int free_idx = -1;
	for (int i = 0; i < (int)ETWS_DISPATCH_QUEUE_CAP; i++) {
		if (!disp->queue[i].used) {
			free_idx = i;
			break;
		}
	}
	if (free_idx < 0) {
		disp->stats.dropped_count++;
		disp_unlock(disp);
		return -ENOSPC;
	}

	disp->queue[free_idx].used = true;
	disp->queue[free_idx].bypass_rules = bypass_rules;
	disp->queue[free_idx].alert = *alert;
	disp->queue[free_idx].ready_mono_ms = disp_mono_ms() + (int64_t)delay_ms;
	disp->queue[free_idx].seq = ++disp->next_seq;
	disp->stats.enqueued_count++;
	disp_signal_wake(disp);
	disp_unlock(disp);
	return 0;
}

int etws_dispatcher_enqueue(etws_dispatcher_t *disp, const etws_alert_t *alert, uint32_t delay_ms)
{
	return enqueue_internal(disp, alert, delay_ms, false);
}

int etws_dispatcher_enqueue_bypass_rules(etws_dispatcher_t *disp, const etws_alert_t *alert)
{
	return enqueue_internal(disp, alert, 0U, true);
}

int etws_dispatcher_notify_secondary(etws_dispatcher_t *disp, const etws_alert_t *alert)
{
	if (!disp || !alert) return -EINVAL;

	int updated = 0;
	disp_lock(disp);
	for (int i = 0; i < (int)ETWS_DISPATCH_QUEUE_CAP; i++) {
		if (!disp->queue[i].used) continue;
		if (disp->queue[i].alert.message_id == alert->message_id &&
		    disp->queue[i].alert.serial_number == alert->serial_number) {
			disp->queue[i].alert = *alert;
			disp->queue[i].ready_mono_ms = disp_mono_ms();
			disp->stats.secondary_updated_count++;
			updated = 1;
			disp_signal_wake(disp);
			break;
		}
	}
	disp_unlock(disp);
	return updated;
}

int etws_dispatcher_flush_wait(etws_dispatcher_t *disp, uint32_t timeout_ms)
{
	if (!disp) return -EINVAL;
	int64_t deadline = disp_mono_ms() + (int64_t)timeout_ms;

	disp_lock(disp);
	for (;;) {
		if (queue_used_count_locked(disp) == 0 && !disp->worker_busy) {
			disp_unlock(disp);
			return 0;
		}
		int64_t rem = deadline - disp_mono_ms();
		if (rem <= 0) {
			disp_unlock(disp);
			return -ETIMEDOUT;
		}
#ifdef ESP_PLATFORM
		disp_unlock(disp);
		TickType_t ticks = pdMS_TO_TICKS((uint32_t)rem);
		if (ticks == 0) ticks = 1;
		(void)xSemaphoreTake(disp->idle_sem, ticks);
		disp_lock(disp);
#else
		struct timespec ts;
		(void)clock_gettime(CLOCK_MONOTONIC, &ts);
		int64_t add_ns = rem * 1000000LL;
		ts.tv_sec += (time_t)(add_ns / 1000000000LL);
		ts.tv_nsec += (long)(add_ns % 1000000000LL);
		if (ts.tv_nsec >= 1000000000L) {
			ts.tv_sec += 1;
			ts.tv_nsec -= 1000000000L;
		}
		(void)pthread_cond_timedwait(&disp->idle_cond, &disp->lock, &ts);
#endif
	}
}

void etws_dispatcher_get_stats(etws_dispatcher_t *disp, etws_dispatcher_stats_t *out)
{
	if (!disp || !out) return;
	disp_lock(disp);
	*out = disp->stats;
	disp_unlock(disp);
}
