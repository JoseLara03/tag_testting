#ifndef ANCHOR_TAB_H
#define ANCHOR_TAB_H

#include <stdbool.h>
#include <stdint.h>

#include "mpoll_core.h"

#define ANCHOR_TAB_MAX           8
#define ANCHOR_TAB_LEVEL_UNKNOWN INT16_MIN
/* Same value as ANCHOR_POOL_EVICT_MISSES in uwb_net_runner.c. */
#define ANCHOR_TAB_EVICT_MISSES  2
/* Same criterion as POS_MIN_SPREAD_M2 in pos_solver.c: smallest twice-triangle
 * area (m^2, x/y) the chosen set may have before a weaker member is swapped. */
#define ANCHOR_TAB_SPREAD_MIN_M2 0.5f

struct anchor_tab_entry {
	uint16_t addr;
	uint8_t  hop;		/* ABCN hop of the last frame heard (1..3) */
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
void    anchor_tab_heard(struct anchor_tab *t, uint16_t addr, uint8_t hop,
			 int32_t x_mm, int32_t y_mm, int32_t z_mm, int16_t level_x10);
void    anchor_tab_round_end(struct anchor_tab *t);
/* Up to 4 valid entries by ema desc (ties -> lower addr). If the set has >= 3
 * anchors and its largest twice-triangle area is below ANCHOR_TAB_SPREAD_MIN_M2,
 * the weakest member is replaced by the next candidate while one remains (the
 * original set is kept if none helps). Finally out[0] is the reporter: lowest
 * hop, then higher ema, then lower addr. Returns the count. */
uint8_t anchor_tab_select(const struct anchor_tab *t, uint16_t out[MPOLL_MAX]);
bool    anchor_tab_pos_m(const struct anchor_tab *t, uint16_t addr, float *x_m, float *y_m);

#endif
