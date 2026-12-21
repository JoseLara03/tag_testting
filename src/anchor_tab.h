#ifndef ANCHOR_TAB_H
#define ANCHOR_TAB_H

#include <stdbool.h>
#include <stdint.h>

#include "mpoll_core.h"

#define ANCHOR_TAB_MAX           8
#define ANCHOR_TAB_LEVEL_UNKNOWN INT16_MIN
/* Copy of ANCLA's ABCN_PHASES (src/abcn_sched.h, also the planner's phase
 * count in edge/tdoa_server/abcn_plan.py), the same way T_ABCN_MS copies the
 * region length: an assigned anchor transmits its ABCN only in the superframes
 * whose counter is congruent to its phase, i.e. it is silent ABCN_PHASES-1 of
 * every ABCN_PHASES discovery rounds BY DESIGN (spec section 5.2). Keep the
 * two equal. */
#define ANCHOR_TAB_ABCN_PHASES   4
/* Consecutive discovery rounds without hearing an anchor before it leaves the
 * table: two full phase cycles, so a phased anchor that misses one of its own
 * turns (a lost frame) is still kept. It was 2 (the old pool's value), which
 * evicted every anchor with phase != "all" on the second silent round and left
 * the table flapping (bench 2026-12-18, hardening plan item 2). */
#define ANCHOR_TAB_EVICT_ROUNDS  (2 * ANCHOR_TAB_ABCN_PHASES)
/* Same criterion as POS_MIN_SPREAD_M2 in pos_solver.c: smallest twice-triangle
 * area (m^2, x/y) the chosen set may have before a weaker member is swapped. */
#define ANCHOR_TAB_SPREAD_MIN_M2 0.5f

struct anchor_tab_entry {
	uint16_t addr;
	uint8_t  hop;		/* ABCN hop of the last frame heard (1..3) */
	int8_t   abcn_slot;	/* ABCN slot 0..SF_ABCN_N_SLOTS-1 from its tx_offset, -1 if not exact */
	int32_t  x_mm, y_mm, z_mm;
	float    ema_x10;	/* EMA of level_x10, alpha 0.3 */
	uint8_t  miss;
	bool     valid, seen;
};

struct anchor_tab {
	struct anchor_tab_entry e[ANCHOR_TAB_MAX];
};

void    anchor_tab_init(struct anchor_tab *t);
void    anchor_tab_round_begin(struct anchor_tab *t);
/* tx_offset_hi32: the ABCN's announced offset from the superframe start; the
 * entry's abcn_slot is its exact inverse over the tag's copy of the ANCLA
 * layout (sf_sync.h SF_ABCN_*), -1 when it is not on a slot boundary or not
 * an anchor slot (plan 4, ruling R10). */
void    anchor_tab_heard(struct anchor_tab *t, uint16_t addr, uint8_t hop,
			 uint32_t tx_offset_hi32,
			 int32_t x_mm, int32_t y_mm, int32_t z_mm, int16_t level_x10);
/* The ABCN slot of the valid entry with the highest level (ema) among those
 * whose slot is known; true and *slot set, or false (none, slot untouched).
 * Informational since ruling R5: the downlink listen covers the whole ABCN
 * region, not one anchor's slot. */
bool    anchor_tab_best_slot(const struct anchor_tab *t, uint8_t *slot);
void    anchor_tab_round_end(struct anchor_tab *t);
/* Up to 4 valid entries by ema desc (ties -> lower addr). If the set has >= 3
 * anchors and its largest twice-triangle area is below ANCHOR_TAB_SPREAD_MIN_M2,
 * the weakest member is replaced by the next candidate while one remains (the
 * original set is kept if none helps). Finally out[0] is the reporter: lowest
 * hop, then higher ema, then lower addr. Returns the count. */
uint8_t anchor_tab_select(const struct anchor_tab *t, uint16_t out[MPOLL_MAX]);
bool    anchor_tab_pos_m(const struct anchor_tab *t, uint16_t addr, float *x_m, float *y_m);

#endif
