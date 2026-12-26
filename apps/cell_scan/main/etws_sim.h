/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Simulated ETWS trigger: generates valid 3GPP TS 36.331 UPER Paging + SIB10 + multi-segment SIB11
 * PDUs and injects them through the real decoder and engine pipeline. */
#ifndef ETWS_SIM_H_
#define ETWS_SIM_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "etws_decode.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
	ETWS_SIM_EARTHQUAKE = 0,
	ETWS_SIM_TSUNAMI,
	ETWS_SIM_EQ_TSUNAMI,
	ETWS_SIM_TEST,
	ETWS_SIM_JALERT,
} etws_sim_preset_t;

#define ETWS_SIM_MAX_SIB11_SEGS 4U
#define ETWS_SIM_MAX_PDU_BYTES  300U

typedef struct {
	uint8_t paging_pdu[16];
	size_t  paging_len;
	uint8_t sib10_pdu[64];
	size_t  sib10_len;
	size_t  sib11_count;
	uint8_t sib11_pdus[ETWS_SIM_MAX_SIB11_SEGS][ETWS_SIM_MAX_PDU_BYTES];
	size_t  sib11_lens[ETWS_SIM_MAX_SIB11_SEGS];
} etws_sim_pdus_t;

bool etws_sim_from_name(const char *name, etws_sim_preset_t *out);
const char *etws_sim_preset_name(etws_sim_preset_t preset);

/* Build valid 3GPP TS 36.331 UPER Paging, SIB10, and multi-segment SIB11 PDUs for the preset. */
int etws_sim_build_pdus(etws_sim_preset_t preset, uint16_t serial_number, etws_sim_pdus_t *out);

/* Decode generated Paging PDU and feed SIB10 + SIB11 PDUs into eng with simulated=true.
 * Uses an auto-incrementing serial number so repeated triggers are not dropped as duplicates.
 * Returns total callback events fired (>0) on success, <0 on error. */
int etws_sim_inject(etws_sim_preset_t preset, etws_engine_t *eng,
		    int64_t mono_ms, int64_t rx_unix_ms);

#ifdef __cplusplus
}
#endif

#endif /* ETWS_SIM_H_ */
