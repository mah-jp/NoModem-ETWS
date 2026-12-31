/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* 3GPP TS 36.331 UPER decoder for LTE Paging (P-RNTI) and ETWS/CMAS SystemInformation (SIB10/11/12),
 * CBS page unwrapping, TS 23.038 DCS text decoding, deduplication, and multi-segment reassembly.
 * Pure C11 portable (zero ESP-IDF dependencies). */
#ifndef ETWS_DECODE_H_
#define ETWS_DECODE_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define ETWS_DEDUP_CAP              16U
#define ETWS_MAX_SEGMENTS           16U
#define ETWS_MAX_SEGMENT_BYTES      256U
#define ETWS_MAX_REASSEMBLED_BYTES  2048U
#define ETWS_REASSEMBLY_TIMEOUT_MS  30000
#define ETWS_TEXT_MAX               512U
#define ETWS_SIB10_GRACE_MS         1500

typedef enum {
	ETWS_CAT_UNKNOWN = 0,
	ETWS_CAT_EARTHQUAKE,         /* msg_id 0x1100 or warningType==0 */
	ETWS_CAT_TSUNAMI,            /* msg_id 0x1101 or warningType==1 */
	ETWS_CAT_EARTHQUAKE_TSUNAMI, /* msg_id 0x1102 or warningType==2 */
	ETWS_CAT_TEST,               /* msg_id 0x1103 or warningType==3 */
	ETWS_CAT_OTHER_JALERT,       /* msg_id 0x1104 or warningType==4 or 0xA000..0xAFFF */
	ETWS_CAT_CMAS,               /* SIB12 0x1112..0x112F */
} etws_category_t;

/* Cell-wide broadcast indicators extracted from PCCH Paging (3GPP TS 36.331).
 * To uphold communications secrecy (Japan Radio Act Article 59), individual
 * subscriber PagingRecords (S-TMSI / IMSI) and even pagingRecordList presence
 * are deliberately never decoded, stored, or exposed here. */
typedef struct {
	bool valid;
	bool system_info_modification;
	bool etws_indication;
	bool cmas_indication;
} etws_paging_t;

typedef struct {
	uint16_t message_id;
	uint16_t serial_number;      /* GS[15:14] | MC[13:4] | UN[3:0] */
	uint8_t  warning_type_code;  /* 7-bit warningType[0] >> 1 */
	bool     emergency_user_alert; /* warningType[0] & 0x01 */
	bool     popup;              /* warningType[1] & 0x80 */
	bool     has_dummy;
} etws_sib10_t;

typedef struct {
	uint16_t message_id;
	uint16_t serial_number;
	bool     is_last_segment;
	uint8_t  segment_number;     /* 0..63 */
	bool     has_dcs;
	uint8_t  dcs;
	uint16_t segment_len;
	uint8_t  segment_data[ETWS_MAX_SEGMENT_BYTES];
} etws_sib11_segment_t;

typedef struct {
	bool has_sib10;
	etws_sib10_t sib10;
	bool has_sib11;
	etws_sib11_segment_t sib11;
	bool has_sib12;
	etws_sib11_segment_t sib12;
} etws_si_result_t;

typedef struct {
	uint16_t message_id;
	uint16_t serial_number;
	etws_category_t category;
	uint8_t  warning_type_code;
	bool     emergency_user_alert;
	bool     popup;
	bool     has_primary;        /* from SIB10 */
	bool     has_secondary;      /* from reassembled SIB11/SIB12 */
	bool     is_test;            /* message_id == 0x1103 || warning_type_code == 3 */
	bool     simulated;          /* true when injected via sim/test trigger */
	uint8_t  dcs;
	int64_t  rx_unix_ms;         /* 0 if clock unknown */
	char     text_utf8[ETWS_TEXT_MAX];
} etws_alert_t;

typedef void (*etws_alert_cb_t)(const etws_alert_t *alert, void *user);

typedef struct {
	bool     used;
	bool     seen_primary;
	bool     seen_secondary;
	bool     has_primary_meta;
	bool     emergency_user_alert;
	bool     popup;
	uint8_t  warning_type_code;
	uint16_t message_id;
	uint16_t serial_number;
	int64_t  rx_unix_ms;
	int64_t  last_seen_ms;
} etws_dedup_entry_t;

typedef struct {
	bool     active;
	bool     is_cmas;
	bool     has_dcs;
	bool     has_last;
	bool     simulated;
	uint8_t  dcs;
	uint8_t  last_seg_num;
	uint16_t message_id;
	uint16_t serial_number;
	uint64_t seg_bitmap;
	int64_t  first_seen_ms;
	int64_t  rx_unix_ms;
	uint16_t seg_len[ETWS_MAX_SEGMENTS];
	uint8_t  seg_data[ETWS_MAX_SEGMENTS][ETWS_MAX_SEGMENT_BYTES];
} etws_reassembly_t;

typedef struct {
	etws_dedup_entry_t dedup[ETWS_DEDUP_CAP];
	size_t dedup_next;
	etws_reassembly_t reasm;
	etws_alert_t last_alert;
	bool has_last_alert;
	etws_alert_cb_t on_primary_alert;
	etws_alert_cb_t on_secondary_update;
	void *user;
	uint32_t primary_count;
	uint32_t secondary_count;
	uint32_t dup_dropped_count;
} etws_engine_t;

/* Decode PCCH-Message (3GPP TS 36.331 UPER) for cell-wide flags only.
 * Skips subscriber PagingRecords (S-TMSI / IMSI) in place without retaining
 * or logging them. Returns 0 on success, -EINVAL/-EBADMSG/-ENOTSUP on error. */
int etws_decode_paging(const uint8_t *pdu, size_t len, etws_paging_t *out);

/* Overwrite transient sensitive buffers (e.g. raw PCCH Paging transport blocks)
 * with zeros using volatile byte stores so the compiler cannot optimize it out. */
void etws_secure_zero(void *buf, size_t len);

/* Decode BCCH-DL-SCH SystemInformation (3GPP TS 36.331 UPER) for SIB10, SIB11, SIB12-r9.
 * Cleanly skips SIB16-v1130 and other open-type extensions.
 * Returns 0 on success, -EINVAL/-EBADMSG/-ENOTSUP on error. */
int etws_decode_system_information(const uint8_t *pdu, size_t len, etws_si_result_t *out);

/* Unwrap CBS 82-byte pages (if applicable) and decode TS 23.038 DCS (UCS-2, GSM 7-bit, 8-bit UTF-8)
 * into NUL-terminated UTF-8 in out_utf8. Returns UTF-8 byte length or negative errno. */
int etws_decode_cbs_text(const uint8_t *raw, size_t raw_len, uint8_t dcs,
			 char *out_utf8, size_t out_cap);

/* Classification & helper constructors. */
const char *etws_strerror(int err);
size_t etws_utf8_next_cp(const char *s, uint32_t *out_cp);
etws_category_t etws_classify(uint16_t message_id, bool has_primary, uint8_t warning_type_code);
const char *etws_category_name(etws_category_t cat);
bool etws_is_test_message(uint16_t message_id, bool has_primary, uint8_t warning_type_code);
void etws_alert_from_sib10(const etws_sib10_t *sib10, int64_t rx_unix_ms,
			   bool simulated, etws_alert_t *out);
void etws_alert_apply_secondary(etws_alert_t *alert, const etws_sib11_segment_t *meta,
				const char *text_utf8, bool is_cmas);

/* Deduplication and multi-segment reassembly engine. */
void etws_engine_init(etws_engine_t *eng, etws_alert_cb_t on_primary,
		      etws_alert_cb_t on_secondary, void *user);
void etws_engine_reset(etws_engine_t *eng);

/* Returns 1 if on_primary_alert fired, 0 if duplicate dropped, <0 on invalid args. */
int etws_engine_feed_sib10(etws_engine_t *eng, const etws_sib10_t *sib10,
			   int64_t mono_ms, int64_t rx_unix_ms, bool simulated);

/* Returns 1 if message completed and on_secondary_update fired, 0 if buffered/duplicate, <0 on error. */
int etws_engine_feed_segment(etws_engine_t *eng, const etws_sib11_segment_t *seg,
			     bool is_cmas, int64_t mono_ms, int64_t rx_unix_ms, bool simulated);

/* Convenience: decode SystemInformation PDU and feed any SIB10/SIB11/SIB12 into engine.
 * Returns >0 if callback(s) fired, 0 if buffered/duplicate/no ETWS, <0 on decode error. */
int etws_engine_feed_si(etws_engine_t *eng, const uint8_t *pdu, size_t len,
			int64_t mono_ms, int64_t rx_unix_ms, bool simulated);

#ifdef __cplusplus
}
#endif

#endif /* ETWS_DECODE_H_ */
