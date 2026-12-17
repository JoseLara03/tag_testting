#ifndef SF_SYNC_H
#define SF_SYNC_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* Pure superframe-sync helpers: the tag may sync on the gateway's 0xE5 beacon
 * or on any anchor's ABCN (0xF1), which announces its own offset from the
 * superframe start. */

#define SF_SYNC_HI32_NS_X1000  4006u   /* 256 DTU = 4.006 ns */

struct sf_sync_src {
	uint16_t addr;       /* gateway: 0 */
	uint8_t  hop;        /* gateway: 0 */
	uint32_t offset_us;  /* gateway: 0 */
};

/* hi32 ticks (256 DTU) -> microseconds, rounded to the nearest. */
uint32_t sf_sync_offset_us(uint32_t offset_hi32);

/* 0xE5 beacon -> gateway source + its frame_counter; valid ABCN with hop 1..3
 * -> anchor source; anything else -> -EBADMSG (outputs untouched). */
int sf_sync_classify(const uint8_t *buf, size_t len, struct sf_sync_src *out,
		     uint32_t *frame_counter);

/* Superframe start in the caller's ms clock: rx_ms - round(offset_us/1000). */
uint32_t sf_sync_start_ms(uint32_t rx_ms, const struct sf_sync_src *s);

/* Gateway beats any anchor; else lower hop; else higher level; else lower addr. */
bool sf_sync_better(const struct sf_sync_src *a, int16_t lvl_a,
		    const struct sf_sync_src *b, int16_t lvl_b);

#endif
