#include "uwb_net.h"
#include "resv_due.h"
#include <string.h>

/* Design §6.1 defaults. Runtime-settable so the constants can be tuned on
 * hardware (against a measured LFCLK tolerance, see design §4.3) rather than
 * by reflashing. Indexed by uwb_tier_t: IDLE = 0, SLOW = 1, FAST = 2. */
/* The default listen_skip of every tier IS that tier's period -- not a separate
 * number that happens to be near it. See the long comment on
 * UWB_LISTEN_SKIP_CAP in uwb_net.h: under contract v3 the gateway reserves
 * airtime per tier and schedules the tag once per tier period, so a skip longer
 * than the period sleeps through slots reserved for that tag and wastes
 * capacity other tags are now competing for.
 *
 * The design's values (300 / 75 / 1) were wrong twice over and the read-clamp
 * to UWB_LISTEN_SKIP_CAP hid half of it: IDLE's 300 clamped to 25, which
 * happens to equal the IDLE period, so IDLE looked fine by accident. SLOW's 75
 * also clamped to 25 -- against a SLOW period of 5, i.e. awake for one in every
 * five slots the gateway had reserved. A clamp is not agreement; deriving the
 * value from the period is.
 *
 * FAST was already 1 for a bench-measured reason that still holds: at a skip of
 * 25 the tag spent its participations on seat maintenance and emitted nothing
 * else. That reason is now the general rule rather than a FAST-only exception.
 *
 * `pwr tier` still overwrites these at runtime for experiments; these are the
 * values a tag boots and `pwr tier reset`s to. tests/uwb_net pins every default
 * against uwb_net_tier_listen_skip() so the two cannot drift apart. */
static const struct uwb_tier_params tier_defaults[UWB_TIER_COUNT] = {
    { UWB_NET_PERIOD_IDLE, 1u },   /* 25 superframes -> 5 s re-sync */
    { UWB_NET_PERIOD_SLOW, 1u },   /* 5 superframes -> 1 s */
    { UWB_NET_PERIOD_FAST, 1u },   /* every superframe */
};

static struct uwb_tier_params tier_params[UWB_TIER_COUNT] = {
    { UWB_NET_PERIOD_IDLE, 1u },
    { UWB_NET_PERIOD_SLOW, 1u },
    { UWB_NET_PERIOD_FAST, 1u },
};

uint16_t uwb_net_tier_period(uwb_tier_t tier)
{
    switch (tier) {
    case UWB_TIER_FAST: return UWB_NET_PERIOD_FAST;
    case UWB_TIER_SLOW: return UWB_NET_PERIOD_SLOW;
    case UWB_TIER_IDLE: return UWB_NET_PERIOD_IDLE;
    default:            return UWB_NET_PERIOD_IDLE;
    }
}

uint16_t uwb_net_tier_listen_skip(uwb_tier_t tier)
{
    uint16_t p = uwb_net_tier_period(tier);

    if (p > UWB_LISTEN_SKIP_CAP) p = UWB_LISTEN_SKIP_CAP;
    if (p == 0u) p = 1u;
    return p;
}

void uwb_net_reset_tier_params(void)
{
    memcpy(tier_params, tier_defaults, sizeof(tier_params));
}

void uwb_net_set_tier_params(uwb_tier_t t, const struct uwb_tier_params *p)
{
    if ((unsigned)t >= UWB_TIER_COUNT || p == NULL) {
        return;
    }
    tier_params[t] = *p;
}

void uwb_net_get_tier_params(uwb_tier_t t, struct uwb_tier_params *out)
{
    if (out == NULL) {
        return;
    }
    /* An unknown tier reads back FAST -- the safe direction: shortest skip,
     * every participation ranges. */
    *out = ((unsigned)t < UWB_TIER_COUNT) ? tier_params[t]
                                          : tier_params[UWB_TIER_FAST];

    if (out->listen_skip > UWB_LISTEN_SKIP_CAP) {
        out->listen_skip = UWB_LISTEN_SKIP_CAP;
    }
    if (out->listen_skip == 0u) {
        out->listen_skip = 1u;
    }
    if (out->range_every == 0u) {
        out->range_every = 1u;
    }
}

uint16_t uwb_net_effective_skip(const struct uwb_net_ctx *c, uwb_tier_t t)
{
    struct uwb_tier_params tp;

    uwb_net_get_tier_params(t, &tp);   /* applies UWB_LISTEN_SKIP_CAP, never 0 */
    /* A downlink-listen window (relayed GRANT / CONFIG) is consecutive
     * superframes: a skip would sleep through the copies it waits for. */
    if (uwb_net_dl_listen_due(c)) {
        return 1u;
    }
    if (c != NULL && !c->blink_mode && c->pinned) {
        /* Plan 5: a tag with a reservation wakes at its own next occurrence (never later), and
         * at least every UWB_LISTEN_SKIP_CAP superframes to keep the beacon sync (a long baseline
         * estimate, spec 5.9, is a bench item). The old STATIC cap below is for a tag that has no
         * reservation. */
        struct twr_resv r;

        uwb_net_resv(c, &r);
        uint32_t d = resv_next_due(&r, c->frame_counter,
                                   resv_ratio(c->dl.moving_p100, c->dl.static_p100),
                                   t == UWB_TIER_FAST);
        if (d == 0u || d > UWB_LISTEN_SKIP_CAP) {
            d = UWB_LISTEN_SKIP_CAP;
        }
        return (uint16_t)d;
    }
    if (c != NULL && !c->blink_mode && t == UWB_TIER_IDLE) {
        /* Naming overdue: the last superframe that named us is a whole naming
         * period behind, so our wake phase no longer meets the gateway's.
         * Listen every superframe until named again; that realigns the phase
         * (a naming comes at least every UWB_NET_PERIOD_IDLE superframes). */
        if ((uint32_t)(c->frame_counter - c->last_sched_fc) >=
            UWB_NET_PERIOD_IDLE) {
            return 1u;
        }
        if (tp.listen_skip > UWB_TWR_STATIC_SKIP_CAP) {
            return UWB_TWR_STATIC_SKIP_CAP;
        }
    }
    return tp.listen_skip;
}

/* ---- sweep gate (see uwb_net.h) ---- */

void uwb_sweep_gate_init(struct uwb_sweep_gate *g)
{
    if (g == NULL) {
        return;
    }
    g->last_discover_ms = 0u;
    g->last_sweep_n     = 0u;
    g->event_rounds     = 0u;
    g->ever_discovered  = false;
}

bool uwb_sweep_gate_rediscover_due(const struct uwb_sweep_gate *g,
                                   uint32_t now_ms)
{
    if (g == NULL) {
        return true;
    }
    /* Signed difference so the ms clock may wrap freely. */
    return !g->ever_discovered
           || g->event_rounds != 0u    /* finish the phase cycle */
           || ((int32_t)(now_ms - g->last_discover_ms)
               >= (int32_t)UWB_NET_REDISCOVER_INTERVAL_MS)
           || (g->last_sweep_n < UWB_NET_MIN_ANCHORS);
}

void uwb_sweep_gate_discovered(struct uwb_sweep_gate *g, uint32_t now_ms,
                               uint8_t n_found)
{
    if (g == NULL) {
        return;
    }
    g->ever_discovered  = true;
    /* THE FIX. Without this the gate latches: see struct uwb_sweep_gate. */
    g->last_sweep_n     = n_found;
    if (++g->event_rounds >= UWB_NET_DISCOVER_ROUNDS) {
        g->event_rounds     = 0u;
        g->last_discover_ms = now_ms;
    }
}

void uwb_sweep_gate_swept(struct uwb_sweep_gate *g, uint8_t n_ranged)
{
    if (g == NULL) {
        return;
    }
    g->last_sweep_n = n_ranged;
}

uwb_tier_t uwb_net_tier_filter(struct uwb_net_ctx *c, bool moving, uint32_t now_ms)
{
    if (moving) {
        /* Promotion is never held: a tag that has started moving should be
         * ranging at the moving cadence now, not in 30 s. */
        c->last_active_ms = now_ms;
        if (c->filt_tier != UWB_TIER_FAST) {
            c->filt_tier     = UWB_TIER_FAST;
            c->tier_since_ms = now_ms;
        }
        return c->filt_tier;
    }

    /* The demotion is held. Signed difference so the ms clock may wrap. Two
     * states only: FAST (moving) and IDLE (static); SLOW is never emitted. */
    if (c->filt_tier != UWB_TIER_IDLE) {
        if ((int32_t)(now_ms - c->last_active_ms) >= (int32_t)UWB_STATIC_HOLD_MS) {
            c->filt_tier     = UWB_TIER_IDLE;
            c->tier_since_ms = now_ms;
        }
    }
    return c->filt_tier;
}

void uwb_net_init(struct uwb_net_ctx *c, const uint8_t eui[8])
{
    memset(c, 0, sizeof(*c));
    memcpy(c->eui, eui, 8);
    c->state     = UWB_ST_SCAN;
    c->tier      = UWB_TIER_FAST;
    c->req_tier  = UWB_TIER_FAST;
    c->filt_tier = UWB_TIER_FAST;
    uwb_dl_init(&c->dl);
}

static uint32_t uwb_net_handle_core(struct uwb_net_ctx *c, const struct uwb_net_event *ev);

void uwb_net_resv(const struct uwb_net_ctx *c, struct twr_resv *r)
{
    r->slot_a    = c->tx_slot;
    r->slot_b    = c->resv_slot_b;
    r->phase     = c->resv_phase;
    r->period_sf = c->resv_period_sf != 0u ? c->resv_period_sf : 1u;
}

uint8_t uwb_net_second_slot(const struct uwb_net_ctx *c)
{
    if (c == NULL || !c->pinned || c->blink_mode || c->tier != UWB_TIER_FAST ||
        c->resv_period_sf != 1u || c->resv_slot_b >= UWB_FRAME_N_CFP ||
        c->resv_slot_b == c->tx_slot) {
        return 0xFFu;
    }
    return c->resv_slot_b;
}

uint16_t uwb_net_lease_len(const struct uwb_net_ctx *c)
{
    return (c != NULL && c->lease_len != 0u) ? c->lease_len : (uint16_t)UWB_NET_LEASE_SF;
}

/* A reservation from the gateway (relayed GRANT refresh or CONFIG) for a tag that holds a seat:
 * follow it, count it as the refresh, and leave the beacon-map fallback (resv_seek) for good. */
static void adopt_resv(struct uwb_net_ctx *c, const struct uwb_net_event *ev)
{
    c->tx_slot          = ev->resv_slot;
    c->resv_slot_b      = ev->resv_slot_b;
    c->resv_period_sf   = ev->resv_period_sf;
    c->resv_phase       = ev->resv_phase;
    c->pinned           = true;
    c->resv_seek        = false;
    c->pin_refresh_seen = true;
    c->pin_ka_miss      = 0;
}

/* Every entry to SCAN: the seat, and with it a pinned reservation, is gone. */
static void to_scan(struct uwb_net_ctx *c)
{
    c->state     = UWB_ST_SCAN;
    c->pinned    = false;
    c->resv_seek = false;
    c->join_wait = false;
    c->dl_listen = false;
    c->pin_ka_miss      = 0;
    c->pin_refresh_seen = false;
}

/* Whether this beacon schedules us, latching the slot when it does. The ONE
 * place every TWR in_map gate reads (ruling R6): a pinned tag's reservation
 * stands in for the slot map, which never names it (it is out of the
 * gateway's rotation and usually synced by ABCNs only). For a pinned tag the
 * gap clock is held at the current superframe on every beacon, so neither
 * UWB_NET_SCHED_GAP_MAX nor the static-skip realign of
 * uwb_net_effective_skip() ever runs on it. */
static bool take_schedule(struct uwb_net_ctx *c, const struct uwb_net_event *ev)
{
    if (c->pinned) {
        struct twr_resv r;

        c->last_sched_fc = ev->frame_counter;
        uwb_net_resv(c, &r);
        /* Plan 5: MOVING uses every occurrence of the reservation, STATIC one in `ratio`. */
        return resv_due(&r, ev->frame_counter,
                        resv_ratio(c->dl.moving_p100, c->dl.static_p100),
                        c->tier == UWB_TIER_FAST);
    }
    if (ev->in_map) {
        c->tx_slot       = ev->map_slot;
        c->last_sched_fc = ev->frame_counter;
        return true;
    }
    return false;
}

/* A pinned tag's CONFIG comes through the relays after its KEEPALIVE reaches
 * the gateway (the KEEPALIVE is the ack): listen for the same window as for a
 * relayed GRANT. Must run after c->frame_counter took this beacon's. */
static void note_keepalive(struct uwb_net_ctx *c)
{
    if (c->resv_seek && !c->pinned && !c->blink_mode) {
        c->dl_listen   = true;
        c->dl_until_fc = c->frame_counter + UWB_NET_RELAY_GRANT_WAIT_SF;
    }
    if (c->pinned && !c->blink_mode) {
        /* A window still open (a KEEPALIVE less than WAIT_SF after the last
         * one) is accounted now, so it is not lost when this one replaces it. */
        if (c->dl_listen && !c->pin_refresh_seen) {
            c->pin_ka_miss++;
        }
        c->dl_listen        = true;
        c->dl_until_fc      = c->frame_counter + UWB_NET_RELAY_GRANT_WAIT_SF;
        c->pin_refresh_seen = false;
    }
}

/* Close a pinned tag's KEEPALIVE window once the beacon of a superframe past
 * it arrives (every refresh heard inside it has been fed by then, whatever
 * order the runner feeds a superframe's DL and its beacon in). True when the
 * UWB_NET_PIN_KA_MISS_MAX-th window in a row closed with no refresh: the pin
 * is dropped and the tag is JOINING again (the caller sends the JOIN). Must run
 * after c->frame_counter took this beacon's. */
static bool pin_window_close(struct uwb_net_ctx *c)
{
    if (c->resv_seek && !c->pinned && c->dl_listen &&
        (int32_t)(c->frame_counter - c->dl_until_fc) > 0) {
        c->dl_listen = false;   /* nothing counted: the map still serves the tag */
        return false;
    }
    if (!c->pinned || !c->dl_listen ||
        (int32_t)(c->frame_counter - c->dl_until_fc) <= 0) {
        return false;
    }
    c->dl_listen = false;
    if (c->pin_refresh_seen) {
        c->pin_ka_miss = 0;
        return false;
    }
    if (++c->pin_ka_miss < UWB_NET_PIN_KA_MISS_MAX) {
        return false;
    }
    c->pinned           = false;
    c->pin_ka_miss      = 0;
    c->pin_refresh_seen = false;
    c->join_wait        = false;
    c->join_retries     = 0;
    c->state            = UWB_ST_JOINING;
    return true;
}

bool uwb_net_cap_tx_due(uint32_t now_ms, uint32_t slot_ms)
{
    return (int32_t)(now_ms - slot_ms) <= (int32_t)UWB_CAP_TX_SLACK_MS;
}

void uwb_net_keepalive_unsent(struct uwb_net_ctx *c)
{
    if (c == NULL) {
        return;
    }
    c->lease_remaining = 0;          /* the next beacon sends it */
    if (c->blink_mode && c->blink_ka_cycles > 0u) {
        c->blink_ka_cycles--;        /* not on air: not an unconfirmed renewal */
    }
    if (c->pinned && c->dl_listen && !c->pin_refresh_seen) {
        c->dl_listen = false;        /* nothing to listen for, nothing to count */
    }
}

uint32_t uwb_net_dl_wait_sf(const struct uwb_net_ctx *c)
{
    if (c == NULL) {
        return 0u;
    }
    if (c->state == UWB_ST_JOINING && c->join_wait) {
        uint32_t el = c->frame_counter - c->join_fc;

        return el < UWB_NET_RELAY_GRANT_WAIT_SF ? UWB_NET_RELAY_GRANT_WAIT_SF - el : 0u;
    }
    if ((c->pinned || c->resv_seek) && c->dl_listen &&
        (int32_t)(c->dl_until_fc - c->frame_counter) > 0) {
        return c->dl_until_fc - c->frame_counter;
    }
    return 0u;
}

bool uwb_net_dl_listen_due(const struct uwb_net_ctx *c)
{
    if (c == NULL || c->blink_mode) {
        return false;
    }
    if (c->state == UWB_ST_JOINING) {
        return true;
    }
    /* The next superframe is frame_counter + 1 at the earliest: due while it
     * is <= dl_until_fc. Signed difference, wrap-safe. */
    return (c->pinned || c->resv_seek) && c->dl_listen &&
           (c->state == UWB_ST_DISCOVER || c->state == UWB_ST_RANGING) &&
           (int32_t)(c->dl_until_fc - c->frame_counter) > 0;
}

static bool same_set(const uint16_t *a, uint8_t na, const uint16_t *b, uint8_t nb)
{
    if (na != nb) {
        return false;
    }
    for (uint8_t i = 0; i < na; i++) {
        bool found = false;

        for (uint8_t j = 0; j < nb && !found; j++) {
            found = a[i] == b[j];
        }
        if (!found) {
            return false;
        }
    }
    return true;
}

bool uwb_net_pos_info_due(struct uwb_net_ctx *c, const uint16_t *anchors, uint8_t n)
{
    if (c == NULL || (anchors == NULL && n != 0u)) {
        return false;
    }
    if (n > 4u) {
        n = 4u;
    }
    if (c->info_valid && same_set(anchors, n, c->info_set, c->info_n) &&
        ++c->info_since < UWB_POS_INFO_EVERY) {
        return false;
    }
    c->info_valid = true;
    c->info_n     = n;
    for (uint8_t i = 0; i < n; i++) {
        c->info_set[i] = anchors[i];
    }
    c->info_since = 0;
    return true;
}

/* Age the seat's lease by the superframes that actually elapsed since the last
 * beacon we saw, not by one.
 *
 * The gateway ages every lease once per superframe whether or not the tag was
 * listening. Decrementing by one per *received* beacon was correct only while
 * the tag participated in every superframe; once it skips, the renewal
 * threshold (LEASE_SF/2) arrives listen_skip times too late -- at
 * listen_skip = 25 the tag would renew after 625 superframes against a lease
 * the gateway reclaims at 50, so it would lose its seat on the very first
 * skip and pay a full JOIN + GRANT + re-discovery to get it back. That costs
 * far more than the skip saves, and it is invisible in the FSM's own state:
 * the tag simply sees `in_map == false` and reports RESCAN seat.
 *
 * Must be called before c->frame_counter is advanced. */
static void lease_age(struct uwb_net_ctx *c, const struct uwb_net_event *ev)
{
    /* Wrap-safe: both counters are uint32 and the gateway's wraps. A backwards
     * jump (gateway restart) produces a huge value and zeroes the lease, which
     * forces a keepalive -- the right answer for a gateway that just rebooted. */
    uint32_t elapsed = ev->frame_counter - c->frame_counter;

    if (c->lease_remaining > elapsed) {
        c->lease_remaining -= (uint16_t)elapsed;
    } else {
        c->lease_remaining = 0;
    }
}

/* UWB_ACT_SEND_ALERT emission rule (design §5): synced states (JOINING /
 * DISCOVER / RANGING) only fire on an actual UWB_EV_BEACON -- never on a
 * miss, because without the beacon the tag does not know where the CAP is
 * and a blind TX could land on the beacon or in someone's CFP slot. SCAN has
 * no sync to protect and no seat to lose, so it fires on both BEACON and
 * BEACON_MISS. `st` is the state the event was handled in (captured before
 * uwb_net_handle() lets the switch below mutate c->state). */
static uint32_t alert_action(uwb_net_state_t st, const struct uwb_net_event *ev)
{
    if (!ev->alert_pending) {
        return UWB_ACT_NONE;
    }
    if (st == UWB_ST_SCAN) {
        if (ev->kind == UWB_EV_BEACON || ev->kind == UWB_EV_BEACON_MISS) {
            return UWB_ACT_SEND_ALERT;
        }
        return UWB_ACT_NONE;
    }
    if (ev->kind == UWB_EV_BEACON) {
        return UWB_ACT_SEND_ALERT;
    }
    return UWB_ACT_NONE;
}

uint32_t uwb_net_handle(struct uwb_net_ctx *c, const struct uwb_net_event *ev)
{
    uwb_net_state_t st0 = c->state;
    uint32_t act = uwb_net_handle_core(c, ev);

    return act | alert_action(st0, ev);
}

static uint32_t uwb_net_handle_core(struct uwb_net_ctx *c, const struct uwb_net_event *ev)
{
    /* Motion updates the requested tier and applies it locally so the ranging
     * cadence changes immediately without waiting for a gateway re-grant. */
    if (ev->kind == UWB_EV_MOTION) {
        c->req_tier = (uwb_tier_t)ev->req_tier;
        c->tier     = (uwb_tier_t)ev->req_tier;
        return UWB_ACT_NONE;
    }

    /* A valid CONFIG_SET addressed to us proves the gateway still holds the
     * seat (it only sends one to a live seat), so it is the ack a BLINK-mode
     * KEEPALIVE otherwise lacks: restart the forced-rejoin count. */
    if (ev->kind == UWB_EV_CONFIG) {
        c->blink_ka_cycles = 0;
        /* Final review I1: a relayed CONFIG for a pinned tag is its refresh
         * (the gateway pushes it INSTEAD of the GRANT refresh); same rules
         * as the GRANT refresh below, reservation followed. */
        if (ev->relay_cfg && (c->pinned || c->resv_seek) && !c->blink_mode &&
            (c->state == UWB_ST_DISCOVER || c->state == UWB_ST_RANGING) &&
            ev->resv_slot < UWB_FRAME_N_CFP && ev->resv_period_sf != 0u) {
            adopt_resv(c, ev);
        }
        return UWB_ACT_NONE;
    }

    /* A relayed GRANT to a seated, pinned tag: the gateway's refresh, one per
     * KEEPALIVE event while the pinned seat is live (UWB_NET_PIN_KA_MISS_MAX).
     * Ours only with our short address; the reservation it carries is the
     * gateway's pin and is followed (it is the same slot in practice). Any
     * other GRANT outside JOINING is ignored, as before. */
    if (ev->kind == UWB_EV_GRANT &&
        (c->state == UWB_ST_DISCOVER || c->state == UWB_ST_RANGING)) {
        if (ev->relay_grant && (c->pinned || c->resv_seek) && !c->blink_mode &&
            ev->g_short_addr == c->short_addr &&
            ev->resv_slot < UWB_FRAME_N_CFP && ev->resv_period_sf != 0u) {
            adopt_resv(c, ev);
            if (ev->g_lease != 0u) {
                c->lease_len = ev->g_lease;
            }
        }
        return UWB_ACT_NONE;
    }

    switch (c->state) {
    case UWB_ST_SCAN:
        if (ev->kind == UWB_EV_BEACON && ev->proto_ver == UWB_NET_PROTO_VER) {
            c->frame_counter = ev->frame_counter;
            c->miss_count = 0;
            c->join_retries = 0;
            c->state = UWB_ST_JOINING;
            return UWB_ACT_SEND_JOIN;
        }
        /* Out of coverage: sleep the radio until the next scheduled probe.
         * This state used to return UWB_ACT_NONE on everything, so an unjoined
         * tag held RX open across ~100% of every superframe and never deep-
         * slept -- straight back to ~66 mA, making out-of-coverage the tag's
         * *worst* power state (Open Work item 3). In SCAN the action means
         * "sleep until the next probe" rather than "until the next
         * superframe": the interval comes from scan_backoff_core, which the
         * runner owns. */
        return UWB_ACT_SLEEP;

    case UWB_ST_JOINING:
        if (ev->kind == UWB_EV_GRANT) {
            if (ev->relay_grant) {
                /* Relayed GRANT (plan 4): no tier, no seat id (R13) -- the tag
                 * keeps its own tier and seat_id 0 (the gateway keys the
                 * KEEPALIVE by short address). The reservation is the
                 * schedule. One the FSM cannot honour (no slot, a slot past
                 * the CFP, period 0) is not a GRANT: keep waiting. BLINK cells
                 * have no relay. */
                if (c->blink_mode || ev->resv_slot >= UWB_FRAME_N_CFP ||
                    ev->resv_period_sf == 0u) {
                    return UWB_ACT_NONE;
                }
                c->seat_id        = 0;
                c->tx_slot        = ev->resv_slot;
                c->resv_slot_b    = ev->resv_slot_b;
                c->resv_period_sf = ev->resv_period_sf;
                c->resv_phase     = ev->resv_phase;
                c->pinned         = true;
                c->resv_seek      = false;
            } else {
                c->seat_id = ev->g_slot;
                c->tier    = (uwb_tier_t)ev->g_tier;
                c->pinned  = false;
                /* Plan 5: in a TWR cell the real reservation follows through the DL. */
                c->resv_seek = !c->blink_mode;
            }
            c->short_addr      = ev->g_short_addr;
            c->lease_remaining = ev->g_lease;
            c->lease_len       = ev->g_lease;
            c->join_wait       = false;
            c->dl_listen       = false;
            if (c->resv_seek) {
                c->dl_listen   = true;   /* the DL GRANT comes right behind the JOIN's GRANT */
                c->dl_until_fc = c->frame_counter + UWB_NET_RELAY_GRANT_WAIT_SF;
            }
            c->pin_ka_miss     = 0;       /* any GRANT: a fresh seat */
            c->pin_refresh_seen = false;
            c->info_valid      = false;   /* first fix after (re)join: INFO */
            c->miss_count      = 0;
            /* Start the unscheduled-gap clock now. Left at 0 it would already
             * look like a 4-billion-superframe gap against any live gateway
             * counter and drop the tag straight back to SCAN. */
            c->last_sched_fc   = c->frame_counter;
            /* Fresh, gateway-confirmed seat -- reset blink mode's forced-
             * rejoin counter too (UWB_NET_BLINK_KA_CYCLES_MAX). */
            c->blink_ka_cycles = 0;
            c->state           = UWB_ST_DISCOVER;
            return UWB_ACT_RUN_DISCOVER;
        }
        if (ev->kind == UWB_EV_GRANT_MISS) {
            if (c->blink_mode) {
                if (++c->join_retries >= UWB_NET_JOIN_RETRY_MAX) {
                    to_scan(c);
                    return UWB_ACT_NONE;
                }
                return UWB_ACT_SEND_JOIN;
            }
            /* TWR cell (B6/R4): the direct GRANT window was empty, but an
             * anchor may have heard the JOIN and the gateway answers through
             * the relays at the earliest two superframes later. Wait for it
             * instead of re-JOINing every superframe; the retry budget counts
             * JOIN attempts only, and SCAN waits for the last window. */
            c->join_retries++;
            c->join_wait = true;
            c->join_fc   = c->frame_counter;
            return UWB_ACT_NONE;
        }
        if (ev->kind == UWB_EV_BEACON &&
            ev->proto_ver == UWB_NET_PROTO_VER) {
            c->miss_count = 0;
            c->frame_counter = ev->frame_counter;
            if (c->blink_mode) {
                return UWB_ACT_SEND_JOIN;   /* retry each beacon until GRANT */
            }
            /* Elapsed superframes by frame counter, so missed superframes count
             * and a counter that jumps back (gateway restart) ends the wait. */
            if (c->join_wait &&
                (uint32_t)(ev->frame_counter - c->join_fc) <= UWB_NET_RELAY_GRANT_WAIT_SF) {
                return UWB_ACT_NONE;        /* listen (uwb_net_dl_listen_due) */
            }
            c->join_wait = false;
            if (c->join_retries >= UWB_NET_JOIN_RETRY_MAX) {
                to_scan(c);
                return UWB_ACT_NONE;
            }
            return UWB_ACT_SEND_JOIN;
        }
        return UWB_ACT_NONE;

    case UWB_ST_DISCOVER:
        /* TDoA has no tag<->anchor binding at all (design spec §7): a
         * blinking tag needs no anchor list, so it must not sit behind the
         * TWR-only >= UWB_NET_MIN_ANCHORS discovery gate that exists solely
         * to build selected[] for a sweep this mode never runs. Skip straight
         * to RANGING on the very next event, whatever it is -- one event's
         * worth of deferred lease renewal here is harmless; UWB_ST_RANGING's
         * own BEACON handling renews it on the very next beacon. */
        if (c->blink_mode) {
            c->state = UWB_ST_RANGING;
            return UWB_ACT_NONE;
        }
        if (ev->kind == UWB_EV_DISCOVERED) {
            c->n_anchors = ev->n_anchors;
            if (ev->n_anchors >= UWB_NET_MIN_ANCHORS) {
                c->state = UWB_ST_RANGING;
                return UWB_ACT_NONE;
            }
            return UWB_ACT_RUN_DISCOVER;    /* retry */
        }
        if (ev->kind == UWB_EV_BEACON_MISS) {
            if (++c->miss_count >= UWB_NET_MISS_MAX) {
                to_scan(c); c->miss_count = 0;
                return UWB_ACT_TO_SCAN;
            }
            return UWB_ACT_NONE;
        }
        if (ev->kind == UWB_EV_BEACON) {
            c->miss_count = 0;
            lease_age(c, ev);
            c->frame_counter = ev->frame_counter;
            const bool sched = take_schedule(c, ev);

            if (!sched && !c->pinned &&
                (uint32_t)(ev->frame_counter - c->last_sched_fc) >
                UWB_NET_SCHED_GAP_MAX) {
                to_scan(c);
                return UWB_ACT_TO_SCAN;
            }
            if (pin_window_close(c)) {
                return UWB_ACT_SEND_JOIN;   /* the pinned seat is presumed gone */
            }

            /* The seat's lease ages every superframe on the gateway, including
             * while we are still discovering.  Renew it here too — otherwise a
             * tag that needs more than the lease to gather >= MIN_ANCHORS is
             * reclaimed and bounced back to SCAN before it can ever range.
             *
             * KEEPALIVE is CAP traffic and owes nothing to the CFP schedule, so
             * it must still go out in a superframe we were NOT scheduled in --
             * otherwise a tag at a slow tier stops renewing exactly while it
             * waits to be scheduled, and the gateway reclaims the seat it is
             * waiting on. */
            uint32_t act = 0;
            if (c->lease_remaining <= (uwb_net_lease_len(c) / 2)) {
                act |= UWB_ACT_SEND_KEEPALIVE;
                c->lease_remaining = uwb_net_lease_len(c);   /* optimistic renew */
                note_keepalive(c);
            }
            if (!sched) {
                return act | UWB_ACT_SLEEP;
            }
            return act | UWB_ACT_RUN_DISCOVER;   /* retry until >= MIN_ANCHORS */
        }
        return UWB_ACT_NONE;

    case UWB_ST_RANGING:
        if (ev->kind == UWB_EV_BEACON_MISS) {
            if (++c->miss_count >= UWB_NET_MISS_MAX) {
                to_scan(c); c->miss_count = 0;
                return UWB_ACT_TO_SCAN;
            }
            return UWB_ACT_NONE;            /* never TX on a missed beacon */
        }
        if (ev->kind == UWB_EV_SWEPT) {
            if (ev->n_anchors < UWB_NET_MIN_ANCHORS) {
                c->state = UWB_ST_DISCOVER;
                return UWB_ACT_RUN_DISCOVER;
            }
            return UWB_ACT_NONE;
        }
        if (ev->kind == UWB_EV_BEACON) {
            c->miss_count = 0;
            lease_age(c, ev);
            c->frame_counter = ev->frame_counter;

            /* BLINK mode: the beacon's slot map is reserved/zero (Task 4B,
             * docs/superpowers/specs/2026-08-30-blink-slotted-mac-design.md
             * section 1.3), so `in_map` is never true here -- there is no
             * per-superframe rotation to read any more. That is BY DESIGN,
             * not a gap to patch around: with BLINK_N_SLOTS (134) exceeding
             * GW_MAX_SEATS (128), every admitted tag has its OWN permanent
             * slot (Task 5, blink_slot_for_seat(seat_id)) and never needs to
             * take turns for one of only N_CFP=11 shared slots the way a TWR
             * tag does. So "am I due" here is governed purely by the tier
             * cadence below, exactly as the design states it ("sf_counter
             * sigue gobernando SI... pero no DONDE", section 1.1) -- WHERE
             * a blinking tag transmits no longer depends on WHEN the
             * gateway's rotation last saw it.
             *
             * Skipping the TWR turn-taking below (tx_slot latch, and the
             * schedule-gap -> SCAN fallback) is required, not optional: an
             * earlier version of this function ran that TWR-only gate
             * unconditionally, and since `in_map` can never be true again
             * once a cell switches to BLINK mode, every blinking tag would
             * silently SLEEP forever, then get force-reset to SCAN once
             * UWB_NET_SCHED_GAP_MAX superframes elapsed since its last (JOIN-
             * time) in_map reading, re-JOIN, re-run discovery, reach RANGING,
             * and repeat -- a ~15 s DISCOVER/RANGING loop that never once
             * reaches UWB_ACT_SEND_BLINK. Caught on the bench, not in review:
             * the symptom was E2/E4 discovery traffic recurring every ~15 s
             * with no BLINK ever going out. */
            /* Pinned (plan 4, R6): the reservation stands in for the map. */
            const bool sched = c->blink_mode || take_schedule(c, ev);

            if (!sched && !c->pinned &&
                (uint32_t)(ev->frame_counter - c->last_sched_fc) >
                UWB_NET_SCHED_GAP_MAX) {
                to_scan(c);
                return UWB_ACT_TO_SCAN;
            }
            if (pin_window_close(c)) {
                return UWB_ACT_SEND_JOIN;   /* the pinned seat is presumed gone */
            }

            uint32_t act = 0;
            if (c->lease_remaining <= (uwb_net_lease_len(c) / 2)) {
                /* BLINK mode: this renewal is about to be optimistic (reset
                 * below with no ack to confirm it actually landed) -- see
                 * UWB_NET_BLINK_KA_CYCLES_MAX's comment for why that can
                 * otherwise cycle forever on a seat the gateway already
                 * reclaimed. Force a rejoin instead of yet another blind
                 * renewal once too many of these have gone by unconfirmed. */
                if (c->blink_mode &&
                    ++c->blink_ka_cycles >= UWB_NET_BLINK_KA_CYCLES_MAX) {
                    to_scan(c);
                    return UWB_ACT_TO_SCAN;
                }
                act |= UWB_ACT_SEND_KEEPALIVE;
                c->lease_remaining = uwb_net_lease_len(c);   /* optimistic renew */
                note_keepalive(c);
            }
            /* Not our turn this superframe: sleep rather than sweep. Under
             * contract v3 this is the ordinary case for every TWR tier but
             * FAST, and it is what lets 11 slots serve 100 tags. Does not
             * apply in BLINK mode -- see above, every admitted tag has a
             * slot every superframe and only the tier cadence below decides
             * whether it uses it. */
            if (!sched) {
                return act | UWB_ACT_SLEEP;
            }
            /* Count participations, not frame counters -- see part_count in
             * uwb_net.h for why the modulo test had to go. */
            struct uwb_tier_params tp;

            uwb_net_get_tier_params(c->tier, &tp);
            c->part_count++;
            if (c->part_count >= tp.range_every) {
                c->part_count = 0;
                /* One cadence slot, two possible emissions -- never both.
                 * TWR sweep by default; a BLINK when the tag has been put in
                 * TDoA mode. */
                act |= c->blink_mode ? UWB_ACT_SEND_BLINK : UWB_ACT_RUN_SWEEP;
            } else {
                act |= UWB_ACT_SLEEP;
            }
            return act;
        }
        return UWB_ACT_NONE;

    default:
        return UWB_ACT_NONE;
    }
}

uint32_t uwb_net_gate_actions(uint32_t act, bool cal_valid)
{
    if (cal_valid) {
        return act;
    }
    return act & ~UWB_ACT_RANGING_MASK;
}
