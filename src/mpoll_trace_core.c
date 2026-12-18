#include "mpoll_trace_core.h"

#include <stdio.h>
#include <string.h>

static bool is_rx_det(uint8_t tag)
{
	return tag == MPT_MP_RX_DET || tag == MPT_AB_RX_DET;
}

void mpoll_trace_reset(struct mpoll_trace *t)
{
	uint32_t cpu = t->cycles_per_us;

	memset(t, 0, sizeof(*t));
	t->cycles_per_us = cpu ? cpu : 1u;
	for (unsigned i = 0; i < MPT_N_TAGS; i++) {
		t->min_us[i] = UINT32_MAX;
	}
}

void mpoll_trace_init(struct mpoll_trace *t, uint32_t cycles_per_us)
{
	memset(t, 0, sizeof(*t));
	t->cycles_per_us = cycles_per_us;
	mpoll_trace_reset(t);
}

void mpoll_trace_mark(struct mpoll_trace *t, uint8_t tag, uint32_t cycles)
{
	if (tag >= MPT_N_TAGS) {
		return;
	}
	t->ring[t->n_marks % MPOLL_TRACE_RING].tag    = tag;
	t->ring[t->n_marks % MPOLL_TRACE_RING].cycles = cycles;
	if (t->n_marks > 0u && !is_rx_det(tag)) {
		/* Unsigned subtraction: correct across the 32-bit wrap. */
		uint32_t us = (cycles - t->last_cycles) / t->cycles_per_us;

		t->cnt[tag]++;
		t->sum_us[tag] += us;
		if (us < t->min_us[tag]) {
			t->min_us[tag] = us;
		}
		if (us > t->max_us[tag]) {
			t->max_us[tag] = us;
		}
	}
	t->last_cycles = cycles;
	t->n_marks++;
}

static uint32_t cap999(uint32_t v)
{
	return v > 999u ? 999u : v;
}

bool mpoll_trace_fmt(const struct mpoll_trace *t, uint8_t tag, char *buf, size_t len)
{
	if (tag >= MPT_N_TAGS || is_rx_det(tag) || t->cnt[tag] == 0u) {
		return false;
	}
	char     path = tag >= MPT_AB_RX_DET ? 'A' : 'M';
	unsigned step = tag & 7u;
	uint32_t mean = (uint32_t)(t->sum_us[tag] / t->cnt[tag]);

	snprintf(buf, len, "%c%u %u %u/%u/%u", path, step,
		 (unsigned)(t->cnt[tag] > 9999u ? 9999u : t->cnt[tag]),
		 (unsigned)cap999(t->min_us[tag]), (unsigned)cap999(mean),
		 (unsigned)cap999(t->max_us[tag]));
	return true;
}
