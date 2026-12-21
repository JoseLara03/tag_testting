#include <errno.h>

#include "sf_sync.h"
#include "twr_frame.h"
#include "uwb_frame_802_15_4z.h"

uint32_t sf_sync_offset_us(uint32_t offset_hi32)
{
	uint64_t ns_x1000 = (uint64_t)offset_hi32 * SF_SYNC_HI32_NS_X1000;

	return (uint32_t)((ns_x1000 + 500000u) / 1000000u);
}

int sf_sync_classify(const uint8_t *buf, size_t len, struct sf_sync_src *out,
		     uint32_t *frame_counter)
{
	uint32_t fc = 0;
	uint16_t src = 0;
	struct twr_abcn ab;
	const uint8_t *dl = NULL;
	uint8_t dl_len = 0;

	if (buf == NULL || out == NULL) {
		return -EBADMSG;
	}
	if (uwb_frame_is_beacon(buf, len) &&
	    uwb_frame_parse_beacon(buf, len, NULL, &fc, NULL, NULL) == 0) {
		out->addr = 0;
		out->hop = 0;
		out->offset_us = 0;
		out->is_gdl = false;
		if (frame_counter != NULL) {
			*frame_counter = fc;
		}
		return 0;
	}
	if (twr_abcn_parse(buf, len, &src, &ab, &dl, &dl_len) != 0) {
		return -EBADMSG;
	}
	if (ab.hop >= 1u && ab.hop <= TWR_HOP_MAX) {
		out->addr = src;
		out->hop = ab.hop;
		out->offset_us = sf_sync_offset_us(ab.tx_offset_hi32);
		out->is_gdl = false;
		if (frame_counter != NULL) {
			*frame_counter = ab.frame_counter;
		}
		return 0;
	}
	/* The gateway's GDL frame (plan 4 D1): only its DL block is of use. */
	if (ab.hop == 0u && src == TWR_ADDR_GW && dl_len > 0u) {
		out->addr = 0;
		out->hop = 0;
		out->offset_us = sf_sync_offset_us(ab.tx_offset_hi32);
		out->is_gdl = true;
		if (frame_counter != NULL) {
			*frame_counter = ab.frame_counter;
		}
		return SF_SYNC_GDL;
	}
	return -EBADMSG;
}

uint32_t sf_sync_start_ms(uint32_t rx_ms, const struct sf_sync_src *s)
{
	return rx_ms - (s->offset_us + 500u) / 1000u;
}

bool sf_sync_better(const struct sf_sync_src *a, int16_t lvl_a,
		    const struct sf_sync_src *b, int16_t lvl_b)
{
	bool ga = a->hop == 0, gb = b->hop == 0;

	if (a->is_gdl || b->is_gdl) {
		return !a->is_gdl;   /* never pick a GDL; a real source beats one */
	}
	if (ga != gb) {
		return ga;
	}
	if (a->hop != b->hop) {
		return a->hop < b->hop;
	}
	if (lvl_a != lvl_b) {
		return lvl_a > lvl_b;
	}
	return a->addr < b->addr;
}
