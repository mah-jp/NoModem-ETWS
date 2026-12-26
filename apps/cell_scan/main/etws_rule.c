/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Conditional dispatch rule evaluator (category, test/sim flags, JST/local time window, cooldown). */
#include "etws_rule.h"

int etws_rule_minute_of_day(int64_t unix_ms, int tz_offset_min)
{
	const int64_t day_ms = INT64_C(86400000);
	int64_t u_mod = unix_ms % day_ms;
	if (u_mod < 0) {
		u_mod += day_ms;
	}
	int64_t tz_min = (int64_t)tz_offset_min % INT64_C(1440);
	if (tz_min < 0) {
		tz_min += INT64_C(1440);
	}
	int64_t local_mod = (u_mod + tz_min * INT64_C(60000)) % day_ms;
	return (int)(local_mod / INT64_C(60000));
}

static bool category_allowed(const etws_rule_config_t *rule, etws_category_t cat)
{
	switch (cat) {
	case ETWS_CAT_EARTHQUAKE:
		return rule->allow_earthquake;
	case ETWS_CAT_TSUNAMI:
		return rule->allow_tsunami;
	case ETWS_CAT_EARTHQUAKE_TSUNAMI:
		return rule->allow_earthquake || rule->allow_tsunami;
	case ETWS_CAT_TEST:
		return rule->allow_test;
	case ETWS_CAT_OTHER_JALERT:
	case ETWS_CAT_CMAS:
	case ETWS_CAT_UNKNOWN:
	default:
		return rule->allow_other;
	}
}

etws_rule_decision_t etws_rule_eval(const etws_rule_config_t *rule,
				    const etws_alert_t *alert,
				    int64_t now_unix_ms,
				    bool clock_valid,
				    int64_t last_dispatch_ms)
{
	if (!rule || !alert || !rule->enabled) {
		return ETWS_RULE_SKIP_DISABLED;
	}
	if (alert->simulated && !rule->allow_simulated) {
		return ETWS_RULE_SKIP_SIMULATED;
	}
	if (alert->is_test && !rule->allow_test) {
		return ETWS_RULE_SKIP_TEST;
	}
	if (!category_allowed(rule, alert->category)) {
		return ETWS_RULE_SKIP_CATEGORY;
	}

	if (rule->time_window_enabled) {
		if (!clock_valid) {
			if (!rule->allow_when_time_unknown) {
				return ETWS_RULE_SKIP_NO_TIME;
			}
		} else {
			int minute = etws_rule_minute_of_day(now_unix_ms, rule->tz_offset_min);
			unsigned start = (unsigned)rule->start_min % 1440U;
			unsigned end = (unsigned)rule->end_min % 1440U;
			bool in_window;
			if (start == end) {
				in_window = true; /* 24-hour window */
			} else if (start < end) {
				in_window = (minute >= (int)start && minute < (int)end);
			} else {
				in_window = (minute >= (int)start || minute < (int)end);
			}
			if (!in_window) {
				return ETWS_RULE_SKIP_TIME_WINDOW;
			}
		}
	}

	if (rule->cooldown_sec > 0U && last_dispatch_ms > 0) {
		int64_t cooldown_ms = (int64_t)rule->cooldown_sec * INT64_C(1000);
		if (now_unix_ms >= last_dispatch_ms &&
		    (now_unix_ms - last_dispatch_ms) < cooldown_ms) {
			return ETWS_RULE_SKIP_COOLDOWN;
		}
	}

	return ETWS_RULE_ALLOW;
}

const char *etws_rule_reason_name(etws_rule_decision_t decision)
{
	switch (decision) {
	case ETWS_RULE_ALLOW:            return "ALLOW";
	case ETWS_RULE_SKIP_DISABLED:    return "SKIP_DISABLED";
	case ETWS_RULE_SKIP_CATEGORY:    return "SKIP_CATEGORY";
	case ETWS_RULE_SKIP_TEST:        return "SKIP_TEST";
	case ETWS_RULE_SKIP_SIMULATED:   return "SKIP_SIMULATED";
	case ETWS_RULE_SKIP_COOLDOWN:    return "SKIP_COOLDOWN";
	case ETWS_RULE_SKIP_TIME_WINDOW: return "SKIP_TIME_WINDOW";
	case ETWS_RULE_SKIP_NO_TIME:     return "SKIP_NO_TIME";
	default:                         return "UNKNOWN";
	}
}
