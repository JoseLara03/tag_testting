#include <math.h>
#include <string.h>

#include "anchor_tab.h"
#include "sf_sync.h"

#define EMA_ALPHA   0.3f
#define EMA_UNKNOWN (-2000.0f)

void anchor_tab_init(struct anchor_tab *t)
{
	memset(t, 0, sizeof(*t));
}

void anchor_tab_round_begin(struct anchor_tab *t)
{
	for (int i = 0; i < ANCHOR_TAB_MAX; i++) {
		t->e[i].seen = false;
	}
}

/* Exact inverse of ANCLA abcn_offset_hi32() over the anchor slots 0..15. */
static int8_t slot_from_offset(uint32_t off)
{
	const uint32_t base = SF_ABCN_UUS_TO_HI32(SF_ABCN_RM0_UUS);
	const uint32_t step = SF_ABCN_UUS_TO_HI32(SF_ABCN_SLOT_UUS);

	if (off < base || (off - base) % step != 0u || (off - base) / step >= SF_ABCN_N_SLOTS) {
		return -1;
	}
	return (int8_t)((off - base) / step);
}

void anchor_tab_heard(struct anchor_tab *t, uint16_t addr, uint8_t hop,
		      uint32_t tx_offset_hi32,
		      int32_t x_mm, int32_t y_mm, int32_t z_mm, int16_t level_x10)
{
	struct anchor_tab_entry *s = NULL;
	bool known = level_x10 != ANCHOR_TAB_LEVEL_UNKNOWN;

	for (int i = 0; i < ANCHOR_TAB_MAX; i++) {
		if (t->e[i].valid && t->e[i].addr == addr) {
			s = &t->e[i];
			break;
		}
	}
	if (s == NULL) {
		for (int i = 0; i < ANCHOR_TAB_MAX; i++) {
			if (!t->e[i].valid) {
				s = &t->e[i];
				break;
			}
		}
		if (s == NULL) {	/* full: replace the lowest ema */
			s = &t->e[0];
			for (int i = 1; i < ANCHOR_TAB_MAX; i++) {
				if (t->e[i].ema_x10 < s->ema_x10) {
					s = &t->e[i];
				}
			}
		}
		memset(s, 0, sizeof(*s));
		s->addr = addr;
		s->valid = true;
		s->ema_x10 = known ? (float)level_x10 : EMA_UNKNOWN;
	} else if (known) {
		s->ema_x10 += EMA_ALPHA * ((float)level_x10 - s->ema_x10);
	}
	s->hop = hop;
	s->abcn_slot = slot_from_offset(tx_offset_hi32);
	s->x_mm = x_mm;
	s->y_mm = y_mm;
	s->z_mm = z_mm;
	s->seen = true;
	s->miss = 0;
}

void anchor_tab_round_end(struct anchor_tab *t)
{
	for (int i = 0; i < ANCHOR_TAB_MAX; i++) {
		struct anchor_tab_entry *s = &t->e[i];

		if (s->valid && !s->seen && ++s->miss >= ANCHOR_TAB_EVICT_ROUNDS) {
			s->valid = false;
		}
	}
}

/* Twice the largest triangle area (m^2, x/y) over the entries idx[0..n-1];
 * the same measure as anchor_spread() in pos_solver.c. */
static float spread_m2(const struct anchor_tab *t, const int *idx, int n)
{
	float best = 0.0f;

	for (int i = 0; i < n; i++) {
		for (int j = i + 1; j < n; j++) {
			for (int k = j + 1; k < n; k++) {
				const struct anchor_tab_entry *a = &t->e[idx[i]];
				const struct anchor_tab_entry *b = &t->e[idx[j]];
				const struct anchor_tab_entry *c = &t->e[idx[k]];
				float cross = ((float)(b->x_mm - a->x_mm) * (float)(c->y_mm - a->y_mm)
					       - (float)(b->y_mm - a->y_mm) * (float)(c->x_mm - a->x_mm))
					      / 1.0e6f;

				if (fabsf(cross) > best) {
					best = fabsf(cross);
				}
			}
		}
	}
	return best;
}

/* true when entry a ranks before entry b by ema desc, then lower addr. */
static bool ema_before(const struct anchor_tab_entry *a, const struct anchor_tab_entry *b)
{
	return a->ema_x10 > b->ema_x10 || (a->ema_x10 == b->ema_x10 && a->addr < b->addr);
}

uint8_t anchor_tab_select(const struct anchor_tab *t, uint16_t out[MPOLL_MAX])
{
	int order[ANCHOR_TAB_MAX];
	int total = 0;
	int n;
	int sel[MPOLL_MAX];

	for (int i = 0; i < ANCHOR_TAB_MAX; i++) {
		if (t->e[i].valid) {
			order[total++] = i;
		}
	}
	for (int i = 1; i < total; i++) {	/* insertion sort, ema desc */
		int v = order[i];
		int j = i - 1;

		while (j >= 0 && ema_before(&t->e[v], &t->e[order[j]])) {
			order[j + 1] = order[j];
			j--;
		}
		order[j + 1] = v;
	}
	n = total < MPOLL_MAX ? total : MPOLL_MAX;
	for (int i = 0; i < n; i++) {
		sel[i] = order[i];
	}

	if (n >= 3 && spread_m2(t, sel, n) < ANCHOR_TAB_SPREAD_MIN_M2) {
		int trial[MPOLL_MAX];

		for (int i = 0; i < n; i++) {
			trial[i] = sel[i];
		}
		for (int next = n; next < total; next++) {
			trial[n - 1] = order[next];	/* replace the weakest member */
			if (spread_m2(t, trial, n) >= ANCHOR_TAB_SPREAD_MIN_M2) {
				for (int i = 0; i < n; i++) {
					sel[i] = trial[i];
				}
				break;
			}
		}
	}

	/* Reporter first: lowest hop, then higher ema, then lower addr. */
	if (n > 1) {
		int r = 0;

		for (int i = 1; i < n; i++) {
			const struct anchor_tab_entry *a = &t->e[sel[i]];
			const struct anchor_tab_entry *b = &t->e[sel[r]];

			if (a->hop < b->hop || (a->hop == b->hop && ema_before(a, b))) {
				r = i;
			}
		}
		if (r != 0) {
			int v = sel[r];

			for (int i = r; i > 0; i--) {
				sel[i] = sel[i - 1];
			}
			sel[0] = v;
		}
	}
	for (int i = 0; i < n; i++) {
		out[i] = t->e[sel[i]].addr;
	}
	return (uint8_t)n;
}

bool anchor_tab_pos_m(const struct anchor_tab *t, uint16_t addr, float *x_m, float *y_m)
{
	for (int i = 0; i < ANCHOR_TAB_MAX; i++) {
		if (t->e[i].valid && t->e[i].addr == addr) {
			*x_m = (float)t->e[i].x_mm / 1000.0f;
			*y_m = (float)t->e[i].y_mm / 1000.0f;
			return true;
		}
	}
	return false;
}

bool anchor_tab_best_slot(const struct anchor_tab *t, uint8_t *slot)
{
	const struct anchor_tab_entry *best = NULL;

	if (t == NULL || slot == NULL) {
		return false;
	}
	for (int i = 0; i < ANCHOR_TAB_MAX; i++) {
		const struct anchor_tab_entry *s = &t->e[i];

		if (s->valid && s->abcn_slot >= 0 && (best == NULL || ema_before(s, best))) {
			best = s;
		}
	}
	if (best == NULL) {
		return false;
	}
	*slot = (uint8_t)best->abcn_slot;
	return true;
}
