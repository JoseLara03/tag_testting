/* Pure step-timing trace for the multi-poll / ABCN receive paths (T1 of the
 * TWR hardening plan). No Zephyr: the glue feeds it k_cycle_get_32() values.
 * Each mark records {tag, cycles} in a ring and, for every tag except the
 * RX_DET of a path, accumulates the delta from the previous mark (us) into
 * count/min/sum/max. Only built into the firmware with CONFIG_TAG_MPOLL_TRACE.
 *
 * Paths: "M" = RESP7 capture in uwb_mpoll_exchange(), "A" = ABCN receive in
 * runner_fn. Steps (printed as the number after the path letter):
 *   0 RX_DET  frame detected (status bit seen); opens a sequence, no row
 *   1 RD_TS   RX timestamp read (M: includes dwt_getframelength())
 *   2 RD_DATA frame data read
 *   3 RD_DIAG ABCN: CIA diagnostics / level read; RESP7: clock offset read
 *   4 REARM   receiver armed again (closes the sequence)
 * Each delta runs from whatever mark precedes it in time, so the order of the
 * marks in the code is the order of the table (RESP7 reads the clock offset
 * before the data, ABCN reads the diagnostics after it). */
#ifndef MPOLL_TRACE_CORE_H
#define MPOLL_TRACE_CORE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define MPOLL_TRACE_RING 32u

enum mpoll_trace_tag {
	MPT_MP_RX_DET = 0,
	MPT_MP_RD_TS,
	MPT_MP_RD_DATA,
	MPT_MP_RD_DIAG,
	MPT_MP_REARM,
	MPT_AB_RX_DET = 8,
	MPT_AB_RD_TS,
	MPT_AB_RD_DATA,
	MPT_AB_RD_DIAG,
	MPT_AB_REARM,
	MPT_N_TAGS = 16
};

struct mpoll_trace_ent {
	uint8_t  tag;
	uint32_t cycles;
};

struct mpoll_trace {
	uint32_t cycles_per_us;
	uint32_t n_marks;                 /* total marks, ring index = n_marks % RING */
	uint32_t last_cycles;
	struct mpoll_trace_ent ring[MPOLL_TRACE_RING];
	uint32_t cnt[MPT_N_TAGS];
	uint32_t min_us[MPT_N_TAGS];
	uint32_t max_us[MPT_N_TAGS];
	uint64_t sum_us[MPT_N_TAGS];
};

void mpoll_trace_init(struct mpoll_trace *t, uint32_t cycles_per_us);
void mpoll_trace_reset(struct mpoll_trace *t);
void mpoll_trace_mark(struct mpoll_trace *t, uint8_t tag, uint32_t cycles);
/* One NUS line (<= 19 chars) "<M|A><step> <n> <min>/<mean>/<max>" with the
 * times in us capped at 999; false when the step has no samples (or is an
 * RX_DET). */
bool mpoll_trace_fmt(const struct mpoll_trace *t, uint8_t tag, char *buf, size_t len);

#endif
