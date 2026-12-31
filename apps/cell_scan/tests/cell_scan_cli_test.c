/* SPDX-License-Identifier: AGPL-3.0-or-later */
/*
 * Black-box behavioral tests for cell_scan_cli:
 *   - cell_scan_parse_mhz_khz (bounds, rounding precision, malformed inputs)
 *   - cell_scan_parse_int_range & cell_scan_parse_i64_range (bounds, overflow, garbage)
 *   - cell_scan_parse_hhmm (24h clock boundaries & rejection)
 *   - cell_scan_validate_http_url (http/https, missing host, whitespace, length limit)
 *   - cell_scan_cli_help_text & cell_scan_cli_usage_for_cmd coverage
 */
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "cell_scan_cli.h"
#include "test_assert.h"

static void test_parse_mhz_khz(void)
{
	const struct {
		const char *input;
		bool expected_ok;
		int32_t expected_khz;
	} cases[] = {
		/* Valid boundaries and rounding */
		{"1840.0",   true,  1840000},
		{"2550.6",   true,  2550600},
		{"2780.0",   true,  2780000},
		{"2142.4",   true,  2142400},
		{"2550.64",  true,  2550600},
		{"2550.66",  true,  2550700},
		{"1840",     true,  1840000},
		{"2780",     true,  2780000},
		/* Out-of-range and malformed inputs */
		{"1839.9",   false, 0},
		{"2780.1",   false, 0},
		{"0.0",      false, 0},
		{"-2550.6",  false, 0},
		{"NaN",      false, 0},
		{"nan",      false, 0},
		{"Inf",      false, 0},
		{"-Inf",     false, 0},
		{"",         false, 0},
		{"abc",      false, 0},
		{"2550.6x",  false, 0},
		{" 2550.6",  false, 0},
		{"2550.6 ",  false, 0},
		{"0x9f6",     false, 0},
		{"0X9F6",     false, 0},
		{"+2550.6",   false, 0},
		{"-2550.6",   false, 0},
		{"+0x1.4p11", false, 0},
		{"0x1.4p11",  false, 0},
		{NULL,        false, 0},
	};

	for (size_t i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
		int32_t khz = -1;
		bool ok = cell_scan_parse_mhz_khz(cases[i].input, &khz);
		TEST_EQ_INT(ok ? 1 : 0, cases[i].expected_ok ? 1 : 0);
		if (cases[i].expected_ok) {
			TEST_EQ_INT(khz, cases[i].expected_khz);
		}
	}

	TEST_CHECK(!cell_scan_parse_mhz_khz("2550.6", NULL));
}

static void test_parse_int_and_i64_range(void)
{
	/* PCI range: 0..503 */
	long val = -999;
	TEST_CHECK(cell_scan_parse_int_range("0", 0, 503, &val) && val == 0);
	TEST_CHECK(cell_scan_parse_int_range("503", 0, 503, &val) && val == 503);
	TEST_CHECK(!cell_scan_parse_int_range("-1", 0, 503, &val));
	TEST_CHECK(!cell_scan_parse_int_range("504", 0, 503, &val));

	/* Gain range: 0..80 */
	TEST_CHECK(cell_scan_parse_int_range("0", 0, 80, &val) && val == 0);
	TEST_CHECK(cell_scan_parse_int_range("80", 0, 80, &val) && val == 80);
	TEST_CHECK(!cell_scan_parse_int_range("-1", 0, 80, &val));
	TEST_CHECK(!cell_scan_parse_int_range("81", 0, 80, &val));

	/* Crystal ppb range: -200000..200000 */
	TEST_CHECK(cell_scan_parse_int_range("-200000", -200000, 200000, &val) && val == -200000);
	TEST_CHECK(cell_scan_parse_int_range("0", -200000, 200000, &val) && val == 0);
	TEST_CHECK(cell_scan_parse_int_range("200000", -200000, 200000, &val) && val == 200000);
	TEST_CHECK(!cell_scan_parse_int_range("-200001", -200000, 200000, &val));
	TEST_CHECK(!cell_scan_parse_int_range("200001", -200000, 200000, &val));

	/* Overflow, underflow, leading space, trailing garbage, empty, NULL */
	TEST_CHECK(!cell_scan_parse_int_range("99999999999999999999999", -200000, 200000, &val));
	TEST_CHECK(!cell_scan_parse_int_range("-99999999999999999999999", -200000, 200000, &val));
	TEST_CHECK(!cell_scan_parse_int_range("12x", 0, 503, &val));
	TEST_CHECK(!cell_scan_parse_int_range(" 12", 0, 503, &val));
	TEST_CHECK(!cell_scan_parse_int_range("12 ", 0, 503, &val));
	TEST_CHECK(!cell_scan_parse_int_range("", 0, 503, &val));
	TEST_CHECK(!cell_scan_parse_int_range(NULL, 0, 503, &val));
	TEST_CHECK(!cell_scan_parse_int_range("12", 0, 503, NULL));

	/* 64-bit unix seconds range: 1700000000..4102444800 */
	int64_t i64 = 0;
	TEST_CHECK(cell_scan_parse_i64_range("1700000000", 1700000000LL, 4102444800LL, &i64));
	TEST_EQ_I64(i64, 1700000000LL);
	TEST_CHECK(cell_scan_parse_i64_range("4102444800", 1700000000LL, 4102444800LL, &i64));
	TEST_EQ_I64(i64, 4102444800LL);
	TEST_CHECK(!cell_scan_parse_i64_range("1699999999", 1700000000LL, 4102444800LL, &i64));
	TEST_CHECK(!cell_scan_parse_i64_range("4102444801", 1700000000LL, 4102444800LL, &i64));
	TEST_CHECK(!cell_scan_parse_i64_range("99999999999999999999999", 0LL, INT64_MAX, &i64));
	TEST_CHECK(!cell_scan_parse_i64_range("-99999999999999999999999", INT64_MIN, 0LL, &i64));
	TEST_CHECK(!cell_scan_parse_i64_range("1700000000x", 1700000000LL, 4102444800LL, &i64));
	TEST_CHECK(!cell_scan_parse_i64_range(" 1700000000", 1700000000LL, 4102444800LL, &i64));
	TEST_CHECK(!cell_scan_parse_i64_range("", 1700000000LL, 4102444800LL, &i64));
	TEST_CHECK(!cell_scan_parse_i64_range(NULL, 1700000000LL, 4102444800LL, &i64));
	TEST_CHECK(!cell_scan_parse_i64_range("1700000000", 1700000000LL, 4102444800LL, NULL));
}

static void test_parse_hhmm(void)
{
	const struct {
		const char *input;
		bool expected_ok;
		uint16_t expected_min;
	} cases[] = {
		{"00:00",  true,  0U},
		{"23:59",  true,  1439U},
		{"09:05",  true,  545U},
		{"18:00",  true,  1080U},
		{"08:00",  true,  480U},
		/* Single-digit hour/minute accepted identically to atom_bridge::parseHhMm */
		{"9:5",    true,  545U},
		/* Invalid clock values and malformed formatting */
		{"24:00",  false, 0U},
		{"12:60",  false, 0U},
		{"-1:00",  false, 0U},
		{"12:-1",  false, 0U},
		{"12:34x", false, 0U},
		{"009:05", false, 0U},
		{"09:005", false, 0U},
		{":05",    false, 0U},
		{"09:",    false, 0U},
		{"0905",   false, 0U},
		{" 09:05", false, 0U},
		{"09:05 ", false, 0U},
		{"",       false, 0U},
		{NULL,     false, 0U},
	};

	for (size_t i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
		uint16_t m = 0xFFFFU;
		bool ok = cell_scan_parse_hhmm(cases[i].input, &m);
		TEST_EQ_INT(ok ? 1 : 0, cases[i].expected_ok ? 1 : 0);
		if (cases[i].expected_ok) {
			TEST_EQ_U32(m, cases[i].expected_min);
		}
	}
	TEST_CHECK(!cell_scan_parse_hhmm("09:05", NULL));
}

static void test_validate_http_url(void)
{
	char err[128];

	/* Valid HTTP and HTTPS URLs */
	TEST_CHECK(cell_scan_validate_http_url("http://homeassistant.local:8123/api/services/light/turn_on",
					       err, sizeof(err)));
	TEST_EQ_STR(err, "");
	TEST_CHECK(cell_scan_validate_http_url("https://example.com/hook?a=1", err, sizeof(err)));
	TEST_CHECK(cell_scan_validate_http_url("http://192.168.1.10", NULL, 0));

	/* Exact max length boundary (191 chars) vs 192 chars */
	char max_url[200];
	memset(max_url, 'a', sizeof(max_url));
	memcpy(max_url, "http://h/", 9);
	max_url[CELL_SCAN_URL_MAX_LEN] = '\0';
	TEST_CHECK(cell_scan_validate_http_url(max_url, err, sizeof(err)));

	max_url[CELL_SCAN_URL_MAX_LEN] = 'b';
	max_url[CELL_SCAN_URL_MAX_LEN + 1U] = '\0';
	TEST_CHECK(!cell_scan_validate_http_url(max_url, err, sizeof(err)));
	TEST_CONTAINS(err, "191");

	/* Rejected URLs with concrete error messages */
	TEST_CHECK(!cell_scan_validate_http_url("", err, sizeof(err)));
	TEST_CONTAINS(err, "empty");

	TEST_CHECK(!cell_scan_validate_http_url(NULL, err, sizeof(err)));
	TEST_CONTAINS(err, "empty");

	TEST_CHECK(!cell_scan_validate_http_url("ftp://example.com/file", err, sizeof(err)));
	TEST_CONTAINS(err, "http://");

	TEST_CHECK(!cell_scan_validate_http_url("http://example.com/with space", err, sizeof(err)));
	TEST_CONTAINS(err, "whitespace");

	TEST_CHECK(!cell_scan_validate_http_url("https://example.com/\ttab", err, sizeof(err)));
	TEST_CONTAINS(err, "whitespace");

	TEST_CHECK(!cell_scan_validate_http_url("http://", err, sizeof(err)));
	TEST_CONTAINS(err, "host");

	TEST_CHECK(!cell_scan_validate_http_url("https:///path", err, sizeof(err)));
	TEST_CONTAINS(err, "host");

	TEST_CHECK(!cell_scan_validate_http_url("http://:8123", err, sizeof(err)));
	TEST_CONTAINS(err, "host");
}

static void test_help_and_usage(void)
{
	const char *help = cell_scan_cli_help_text();
	TEST_CHECK(help != NULL);

	const char *all_cmds[] = {
		"scan", "autoscan", "timescan", "time", "lock", "xtal", "oled",
		"etws", "buzzer", "diag", "gain", "ppb", "heap", "selftest",
		"version", "reset", "softsim", "help",
	};
	for (size_t i = 0; i < sizeof(all_cmds) / sizeof(all_cmds[0]); i++) {
		TEST_CONTAINS(help, all_cmds[i]);
	}
	TEST_CONTAINS(help, "1840.0..2780.0");
	TEST_CONTAINS(help, "0..503");
	TEST_CONTAINS(help, "0..80");
	TEST_CONTAINS(help, "-200000..200000");

	const char *usage_cmds[] = {
		"help", "?", "scan", "autoscan", "timescan", "time", "lock",
		"xtal", "oled", "etws", "buzzer", "diag", "gain", "ppb",
		"heap", "selftest", "softsim", "version", "reset",
	};
	for (size_t i = 0; i < sizeof(usage_cmds) / sizeof(usage_cmds[0]); i++) {
		const char *u = cell_scan_cli_usage_for_cmd(usage_cmds[i]);
		TEST_CHECK(u != NULL);
		TEST_CONTAINS(u, "usage:");
	}
	TEST_CONTAINS(cell_scan_cli_usage_for_cmd("softsim"), "softsim");
	TEST_CONTAINS(cell_scan_cli_usage_for_cmd("version"), "version");
	TEST_CONTAINS(cell_scan_cli_usage_for_cmd("reset"), "reset");

	TEST_CONTAINS(cell_scan_cli_usage_for_cmd("lock"), "1840.0..2780.0");
	TEST_CONTAINS(cell_scan_cli_usage_for_cmd("lock"), "0..503");
	TEST_CONTAINS(cell_scan_cli_usage_for_cmd("xtal"), "set");
	TEST_CONTAINS(cell_scan_cli_usage_for_cmd("xtal"), "-50000..50000");
	TEST_CONTAINS(cell_scan_cli_usage_for_cmd("gain"), "0..80");
	TEST_CONTAINS(cell_scan_cli_usage_for_cmd("ppb"), "-200000..200000");

	TEST_CHECK(cell_scan_cli_usage_for_cmd("nonexistent_cmd") == NULL);
	TEST_CHECK(cell_scan_cli_usage_for_cmd("") == NULL);
	TEST_CHECK(cell_scan_cli_usage_for_cmd(NULL) == NULL);
}

int main(void)
{
	test_parse_mhz_khz();
	test_parse_int_and_i64_range();
	test_parse_hhmm();
	test_validate_http_url();
	test_help_and_usage();
	puts("cell_scan_cli parser, validator, and help/usage tests passed");
	return 0;
}
