#ifndef SF_SYNC_H
#define SF_SYNC_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* Pure superframe-sync helpers: the tag may sync on the gateway's 0xE5 beacon
 * or on any anchor's ABCN (0xF1), which announces its own offset from the
 * superframe start. */

#define SF_SYNC_HI32_NS_X1000  4006u   /* 256 DTU = 4.006 ns */

/* ABCN superframe layout: COPIES of ANCLA src/abcn_sched.h (plan 4, D1/D2:
 * ABCN_DL_BUDGET_B 48 -> ABCN_SLOT_UUS 1220, GDL slot 16 after the 16
 * assignable ones). The tag cannot include that header (Zephyr/ESP32 side);
 * tests/abcn_pin compiles these against it and fails when the anchor moves.
 * Times are uus from the gateway beacon's RMARKER. */
#define SF_ABCN_RM0_UUS         2000u   /* ABCN_RM0_UUS: RMARKER of slot 0 */
#define SF_ABCN_SLOT_UUS        1220u   /* ABCN_SLOT_UUS */
#define SF_ABCN_N_SLOTS         16u     /* ABCN_N_SLOTS: anchor slots 0..15 */
#define SF_ABCN_GDL_SLOT        16u     /* ABCN_GDL_SLOT: the gateway's downlink frame */
#define SF_ABCN_REGION_END_UUS  (SF_ABCN_RM0_UUS + (SF_ABCN_N_SLOTS + 1u) * SF_ABCN_SLOT_UUS)
/* uus -> 256-DTU (hi32) ticks, as ANCLA's LOCAL_UUS_TO_HI32 (x * 65536 >> 8). */
#define SF_ABCN_UUS_TO_HI32(uus) ((uint32_t)(uus) * 256u)
/* The ABCN region in the tag's ms clock: ceil(END * 1.025641 us/uus / 1000)
 * = 24 ms for 22740 uus (the runner's T_ABCN_MS). */
#define SF_T_ABCN_MS \
	((uint32_t)(((uint64_t)SF_ABCN_REGION_END_UUS * 1025641ULL + 999999999ULL) / 1000000000ULL))

struct sf_sync_src {
	uint16_t addr;       /* gateway: 0 */
	uint8_t  hop;        /* gateway: 0 */
	uint32_t offset_us;  /* gateway: 0 */
	/* The gateway downlink (GDL) frame: a hop-0 ABCN from 0x0000 carrying a DL
	 * block in slot SF_ABCN_GDL_SLOT (plan 4 D1). Read only for that block
	 * (dl_rx_scan()); NEVER a sync source. */
	bool     is_gdl;
};

/* sf_sync_classify() return for a GDL frame: positive, so a caller that tests
 * "== 0" for a sync frame cannot take it for one. */
#define SF_SYNC_GDL 1

/* hi32 ticks (256 DTU) -> microseconds, rounded to the nearest. */
uint32_t sf_sync_offset_us(uint32_t offset_hi32);

/* 0xE5 beacon -> gateway source + its frame_counter; valid ABCN with hop 1..3
 * -> anchor source (both return 0, is_gdl false); a hop-0 ABCN from 0x0000
 * with a non-empty DL block -> SF_SYNC_GDL (is_gdl true, addr 0, hop 0, its
 * offset and frame_counter); anything else -> -EBADMSG (outputs untouched). */
int sf_sync_classify(const uint8_t *buf, size_t len, struct sf_sync_src *out,
		     uint32_t *frame_counter);

/* Superframe start in the caller's ms clock: rx_ms - round(offset_us/1000). */
uint32_t sf_sync_start_ms(uint32_t rx_ms, const struct sf_sync_src *s);

/* Gateway beats any anchor; else lower hop; else higher level; else lower addr.
 * A GDL (is_gdl) is never better than anything, and anything real beats it. */
bool sf_sync_better(const struct sf_sync_src *a, int16_t lvl_a,
		    const struct sf_sync_src *b, int16_t lvl_b);

#endif
