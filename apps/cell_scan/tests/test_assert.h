/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Minimal diagnostic test assertions that remain active even under -DNDEBUG. */
#ifndef TEST_ASSERT_H_
#define TEST_ASSERT_H_

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define TEST_FAIL_MSG(fmt, ...)                                                     \
	do {                                                                        \
		fprintf(stderr, "FAIL %s:%d: " fmt "\n", __FILE__, __LINE__,        \
			##__VA_ARGS__);                                             \
		abort();                                                            \
	} while (0)

#define TEST_CHECK(expr)                                                            \
	do {                                                                        \
		if (!(expr)) {                                                      \
			TEST_FAIL_MSG("expected true: %s", #expr);                  \
		}                                                                   \
	} while (0)

#define TEST_EQ_INT(actual, expected)                                               \
	do {                                                                        \
		long long _a = (long long)(actual);                                 \
		long long _e = (long long)(expected);                               \
		if (_a != _e) {                                                     \
			TEST_FAIL_MSG("%s == %lld, expected %lld",                  \
				      #actual, _a, _e);                             \
		}                                                                   \
	} while (0)

#define TEST_EQ_U32(actual, expected)                                               \
	do {                                                                        \
		unsigned long long _a = (unsigned long long)(actual);               \
		unsigned long long _e = (unsigned long long)(expected);             \
		if (_a != _e) {                                                     \
			TEST_FAIL_MSG("%s == %llu (0x%llX), expected %llu (0x%llX)",\
				      #actual, _a, _a, _e, _e);                     \
		}                                                                   \
	} while (0)

#define TEST_EQ_I64(actual, expected)                                               \
	do {                                                                        \
		long long _a = (long long)(actual);                                 \
		long long _e = (long long)(expected);                               \
		if (_a != _e) {                                                     \
			TEST_FAIL_MSG("%s == %lld, expected %lld",                  \
				      #actual, _a, _e);                             \
		}                                                                   \
	} while (0)

#define TEST_EQ_STR(actual, expected)                                               \
	do {                                                                        \
		const char *_a = (actual);                                          \
		const char *_e = (expected);                                        \
		if (!_a || !_e || strcmp(_a, _e) != 0) {                            \
			TEST_FAIL_MSG("%s == \"%s\", expected \"%s\"",              \
				      #actual, _a ? _a : "(null)",                  \
				      _e ? _e : "(null)");                          \
		}                                                                   \
	} while (0)

#define TEST_CONTAINS(haystack, needle)                                             \
	do {                                                                        \
		const char *_h = (haystack);                                        \
		const char *_n = (needle);                                          \
		if (!_h || !_n || strstr(_h, _n) == NULL) {                         \
			TEST_FAIL_MSG("expected \"%s\" to contain \"%s\"",          \
				      _h ? _h : "(null)", _n ? _n : "(null)");      \
		}                                                                   \
	} while (0)

#endif /* TEST_ASSERT_H_ */
