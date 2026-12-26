/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Conditional dispatch rule evaluator (category, test/sim flags, JST/local time window, cooldown). */
#ifndef ETWS_RULE_H_
#define ETWS_RULE_H_

#include <stdbool.h>
#include <stdint.h>

#include "etws_config.h"
#include "etws_decode.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
	ETWS_RULE_ALLOW = 0,
	ETWS_RULE_SKIP_DISABLED,
	ETWS_RULE_SKIP_CATEGORY,
	ETWS_RULE_SKIP_TEST,
	ETWS_RULE_SKIP_SIMULATED,
	ETWS_RULE_SKIP_COOLDOWN,
	ETWS_RULE_SKIP_TIME_WINDOW,
	ETWS_RULE_SKIP_NO_TIME,
} etws_rule_decision_t;

/* Compute local minute of day (0..1439) using floor division so negative wrap is exact. */
int etws_rule_minute_of_day(int64_t unix_ms, int tz_offset_min);

/* Evaluate rule against alert, current UTC timestamp, clock validity, and last dispatch timestamp. */
etws_rule_decision_t etws_rule_eval(const etws_rule_config_t *rule,
				    const etws_alert_t *alert,
				    int64_t now_unix_ms,
				    bool clock_valid,
				    int64_t last_dispatch_ms);

const char *etws_rule_reason_name(etws_rule_decision_t decision);

#ifdef __cplusplus
}
#endif

#endif /* ETWS_RULE_H_ */
