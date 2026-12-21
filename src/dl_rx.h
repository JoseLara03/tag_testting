#ifndef DL_RX_H
#define DL_RX_H

/* What the tag takes from an ABCN / GDL downlink block (plan 4, Task 12).
 * Pure: no radio, no Zephyr; host-tested in tests/dl_rx/.
 *
 * The block is the DL part of an ABCN (twr_abcn_parse()'s dl/dl_len): an
 * anchor's ABCN repeats the elements routed through it (twr_dl_for_relay()),
 * the gateway's GDL frame (hop 0, sf_sync_classify() == SF_SYNC_GDL) carries
 * them all. The tag is never a relay, so it ignores the path and keeps only
 * the elements addressed to it. */

#include <stdbool.h>
#include <stdint.h>

#include "twr_frame.h"
#include "uwb_frame_802_15_4z.h"
#include "uwb_net.h"

enum dl_rx_kind { DL_RX_NONE, DL_RX_GRANT, DL_RX_CONFIG };

struct dl_rx_out {
	enum dl_rx_kind      kind;
	struct twr_dl_grant  grant;    /* valid for DL_RX_GRANT */
	struct twr_dl_config config;   /* valid for DL_RX_CONFIG */
};

/* Keeps, in block order, up to `max` elements for this tag:
 *  - GRANT when want_grant, dest == TWR_ADDR_BCAST and the payload's EUI is
 *    my_eui (the tag has no short address yet);
 *  - CONFIG when my_addr is a real address (not 0, not BCAST) and dest ==
 *    my_addr, with valid periods (twr_dl_config_get()).
 * Everything else is skipped (other tags, anchor elements CMD/ASSIGN/SURVEY,
 * a GRANT or CONFIG whose payload is short or invalid).
 * Returns the count kept (0..max), or -EBADMSG for a NULL pointer or a block
 * that does not frame to its end (then `out` is untouched: the block is
 * validated whole before anything is written). */
int dl_rx_scan(const uint8_t *dl, uint8_t dl_len, const uint8_t my_eui[8], uint16_t my_addr,
	       bool want_grant, struct dl_rx_out *out, int max);

/* The FSM event for a relayed GRANT: UWB_EV_GRANT with relay_grant set,
 * g_short_addr / g_lease from the GRANT and the reservation (slot_a,
 * period_sf, phase). Everything else zero (no tier, no seat id: R13). */
void dl_rx_grant_event(const struct twr_dl_grant *g, struct uwb_net_event *ev);

/* The FSM event for a relayed CONFIG addressed to us (final review I1):
 * UWB_EV_CONFIG with relay_cfg set and the reservation it carries (slot_a,
 * period_sf, phase): for a pinned tag it is the gateway's refresh. Everything
 * else zero. */
void dl_rx_config_event(const struct twr_dl_config *c, struct uwb_net_event *ev);

/* A relayed CONFIG (periods in 100 ms units, D10) as the uwb_dl input:
 * superframes = ceil(p / 2) (a superframe is ~200 ms); action / arg / act_seq
 * copied, flags 0. -EINVAL for NULL, -ERANGE when a period is past
 * UWB_CFG_SF_MAX superframes (out untouched); uwb_dl_apply() checks the rest. */
int dl_rx_config_set(const struct twr_dl_config *c, struct uwb_config_set *out);
/* Plan 5: the exact periods of a relayed CONFIG (100 ms units) for uwb_dl_set_p100(). Same
 * validity rule as the codec (1 <= m <= s <= 3000): -EINVAL otherwise. */
int dl_rx_config_p100(const struct twr_dl_config *c, uint16_t *m100, uint16_t *s100);

#endif /* DL_RX_H */
