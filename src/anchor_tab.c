#include <string.h>

#include "anchor_tab.h"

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

void anchor_tab_heard(struct anchor_tab *t, uint16_t addr,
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

		if (s->valid && !s->seen && ++s->miss >= ANCHOR_TAB_EVICT_MISSES) {
			s->valid = false;
		}
	}
}

uint8_t anchor_tab_select(const struct anchor_tab *t, uint16_t out[MPOLL_MAX])
{
	bool used[ANCHOR_TAB_MAX] = { false };
	uint8_t n = 0;

	while (n < MPOLL_MAX) {
		int best = -1;

		for (int i = 0; i < ANCHOR_TAB_MAX; i++) {
			if (!t->e[i].valid || used[i]) {
				continue;
			}
			if (best < 0 || t->e[i].ema_x10 > t->e[best].ema_x10 ||
			    (t->e[i].ema_x10 == t->e[best].ema_x10 &&
			     t->e[i].addr < t->e[best].addr)) {
				best = i;
			}
		}
		if (best < 0) {
			break;
		}
		used[best] = true;
		out[n++] = t->e[best].addr;
	}
	return n;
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
