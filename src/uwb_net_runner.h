#ifndef UWB_NET_RUNNER_H_
#define UWB_NET_RUNNER_H_

#include <stdint.h>
#include "uwb_net.h"   /* uwb_tier_t */

/* Start the MAC runner thread. Call after uwb_init() and uwb_ss_initiator_start(). */
void uwb_net_runner_start(const uint8_t eui[8]);

/* Minimum bytes ever left unused on the runner thread stack. The runner's
 * deepest path is pos_solve() (CMSIS-DSP matrix inversion, float matrices in
 * locals). Requires CONFIG_INIT_STACKS; returns 0 when unavailable. */
size_t uwb_net_runner_stack_unused(void);

/* Set the tier directly, bypassing the motion hysteresis; the runner feeds
 * UWB_EV_MOTION on the next superframe. Safe from ISR or any thread. Note that
 * uwb_net_tier_filter() re-evaluates every superframe, so this is an override
 * for one superframe rather than a latch -- motion wins on the next pass. */
void uwb_net_set_tier(uwb_tier_t t);

/* Report the raw LIS2HH12 motion state. The runner runs it through
 * uwb_net_tier_filter() (design §6.2 hysteresis) and, on an activity edge,
 * drops the coverage-probe ladder back to rung 0. Safe from ISR. */
void uwb_net_set_moving(bool moving);

/* Cut short whatever sleep the runner is in and force a full-window beacon
 * re-sync on the next pass. Safe from ISR and from any thread.
 *
 * Needed because the runner sleeps through whole superframes: without it a
 * motion edge would take up to a full skip (60 s at the IDLE tier) to raise
 * the tier, and a HELP press the same to reach the air. */
void uwb_net_runner_wake(void);

#include <stdbool.h>

/* Layer-1 power saving: enable/disable DW3000 SLEEP between superframes.
 * Default enabled. Toggled at runtime via the `pwr sleep on|off` NUS command. */
void uwb_radio_set_sleep_enabled(bool en);
bool uwb_radio_sleep_enabled(void);

/* Bench: keep the MOVING state (FAST tier) while the tag is still, so a TWR
 * cell names it every superframe and its lease is renewed at the moving
 * cadence. In a TWR cell the cadence comes from the tier table and the tier the
 * tag requests, and the STATIC state (IDLE, every 25 superframes) both slows the
 * fixes to one per 5 s and renews the lease right on its deadline (seat lost,
 * RESCAN seat). Not persistent; `pwr fast on|off`. The POS7 MOVING flag still
 * reports the accelerometer. Real per-state periods in TWR are plan 5. */
void uwb_net_runner_force_fast(bool on);
bool uwb_net_runner_force_fast_get(void);

/* `pwr sched` -- beacon scheduler state. Returns false before the first
 * re-sync of either kind. Any out pointer may be NULL. Read without a lock
 * from the BT RX thread; the values are advisory. */
bool uwb_net_runner_sched_get(uint32_t *period_q16, uint32_t *window_ms,
                              uint32_t *eff_skip, uint32_t *misses,
                              uint32_t *ok_count, uint32_t *miss_count);

/* `pwr schedrst` -- zero the ok/miss counters, leaving the estimate alone. */
void uwb_net_runner_sched_reset_stats(void);

/* `pwr dl` -- downlink counters: CONFIG_SETs applied, windows skipped because
 * they would not fit before the BLINK, and CONFIG_SETs rejected as invalid. */
void uwb_net_runner_dl_get(uint32_t *rx, uint32_t *skip, uint32_t *bad);

/* `dl` -- relay downlink of a TWR cell (plan 4: ABCN DL blocks + GDL frame). */
struct uwb_rdl_stats {
    uint32_t grants;      /* relayed GRANTs fed to the FSM (JOIN answers and refreshes) */
    uint32_t listens;     /* DL-listen superframes (the attempts) */
    uint32_t configs;     /* relayed CONFIGs applied */
    uint32_t bad;         /* DL blocks that did not frame, CONFIGs refused */
    uint32_t pin_drop;    /* pins dropped after UWB_NET_PIN_KA_MISS_MAX silent windows */
    uint8_t  pin_slot;    /* pinned CFP slot, 0xFF = not pinned */
    uint8_t  ka_miss;     /* KEEPALIVE windows closed in a row without a refresh */
    uint32_t wait_sf;     /* superframes left in the open DL wait, 0 = none */
    uint32_t cap_late;    /* CAP frames skipped: their mini-slot instant had passed */
};
void uwb_net_runner_rdl_get(struct uwb_rdl_stats *out);
void uwb_net_runner_rdl_reset(void);   /* counters only, not the snapshot */

/* `ab` -- superframe-sync source and passive-discovery counters. */
struct uwb_ab_stats {
    bool     src_valid;
    uint16_t src_addr;    /* 0 = the gateway */
    uint8_t  src_hop;     /* 0 = the gateway */
    uint32_t offset_us;   /* announced offset of the source from the superframe start */
    uint8_t  tab_n;       /* valid anchor-table entries after the last round */
    uint8_t  heard;       /* anchors heard in the last passive round */
    uint32_t rx_total;    /* ABCN frames received (cleared by `ab rst`) */
};
void uwb_net_runner_ab_get(struct uwb_ab_stats *out);
void uwb_net_runner_ab_reset(void);

/* `pwr scan` -- coverage-probe ladder rung and the interval it implies. */
void uwb_net_runner_scan_get(uint8_t *rung, uint32_t *next_ms);

#endif /* UWB_NET_RUNNER_H_ */
