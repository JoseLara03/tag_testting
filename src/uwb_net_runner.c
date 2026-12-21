/*
 * uwb_net_runner.c — DW3000 radio_ops runner driving the MAC FSM (uwb_net).
 *
 * Each superframe: RX beacon -> build uwb_net_event -> uwb_net_handle ->
 * execute returned action flags (JOIN / KEEPALIVE / DISCOVER / SWEEP / SLEEP).
 *
 * Ranging primitives (uwb_mpoll_exchange, wait_event) are shared from
 * uwb_ss_initiator.c.  Frame builders/parsers come from uwb_frame_802_15_4z.
 */

#include "uwb_net_runner.h"
#include "uwb_radio_ops.h"
#include "uwb_net.h"
#include "uwb_frame_802_15_4z.h"
#include "uwb_ss_initiator.h"
#include "twr_frame.h"
#include "mpoll_core.h"
#include "anchor_tab.h"
#include "sf_sync.h"
#include "dl_rx.h"
#include "pos_solver.h"
#include "pos_ekf.h"
#include "pos_cfg.h"
#include "uwb_radio_owner.h"
#include "port.h"
#include "deca_device_api.h"
#include "phy_config.h"
#include "cal.h"
#include "rx_stats.h"
#include "beacon_track_core.h"
#include "beacon_sched_core.h"
#include "scan_backoff_core.h"
#include "tag_alert.h"
#include "blink_cfg.h"
#include "uwb_dl.h"
#include "tag_ui.h"
#ifdef CONFIG_TAG_MPOLL_TRACE
#include <zephyr/logging/log.h>
#endif
#include <zephyr/kernel.h>
#include <zephyr/random/random.h>
#include <string.h>
#include <errno.h>

/* Interrupt mask for beacon/grant RX; mirrors INT_RX_PHASE in uwb_ss_initiator.c. */
#ifdef CONFIG_TAG_MPOLL_TRACE
LOG_MODULE_REGISTER(runner, LOG_LEVEL_INF);
#endif

#define INT_RX_PHASE  (DWT_INT_RXFCG_BIT_MASK | DWT_INT_RXFTO_BIT_MASK | \
                       DWT_INT_RXPTO_BIT_MASK  | SYS_STATUS_ALL_RX_ERR)

/* ---- v1 timing constants (protocol contract §2.1) ---- */
#define T_SUPERFRAME_MS   200u
#define DW_WAKE_GUARD_MS    5u   /* wake the DW3000 this long before the next beacon
                                  * (covers >=500 us WAKEUP pulse + 2 ms settle +
                                  * checkidlerc + dwt_restoreconfig) */

/* Narrow beacon window (Spec 2) — all adjustable. GUARD ≈ 2× the measured
 * ~±2.6 ms arrival jitter; the wake margin reuses DW_WAKE_GUARD_MS. */
#define BT_GUARD_MS    5u
#define BT_WARMUP_N    8u
#define BT_EMA_SHIFT   3u
#define T_BEACON_MS         2u   /* ~1.5 ms, round up */
#define T_GUARD_MS          1u   /* ~0.5 ms, round up */
#define T_SLOT_MS           8u   /* multi-poll slot (plan 2/3); was 24 for the 4-anchor sequential sweep */
#define T_MINISLOT_MS       2u   /* ~1.5 ms, round up */
#define N_CAP               UWB_FRAME_N_CAP   /* 4 */
#define N_CFP               UWB_FRAME_N_CFP   /* 11 */

/* ABCN region of the TWR superframe (proto 7, plan 4 layout). The numbers are
 * the tag's COPIES of ANCLA src/abcn_sched.h in sf_sync.h (SF_ABCN_*):
 * ABCN_REGION_END_UUS = ABCN_RM0_UUS + (ABCN_N_SLOTS + 1) * ABCN_SLOT_UUS =
 * 2000 + 17 * 1220 = 22740 uus after the gateway beacon's RMARKER (16 anchor
 * slots plus the gateway's GDL slot). T_ABCN_MS = ceil(22740 * 1.025641 /
 * 1000) = 24 ms. This assert only checks the tag against ITSELF; the
 * cross-repo check is tests/abcn_pin (compiled against the ANCLA header). */
#define ABCN_REGION_END_UUS SF_ABCN_REGION_END_UUS
#define T_ABCN_MS           SF_T_ABCN_MS
BUILD_ASSERT(T_ABCN_MS == 24u, "T_ABCN_MS: re-derive from ANCLA abcn_sched.h (tests/abcn_pin)");
BUILD_ASSERT(UWB_NET_DISCOVER_ROUNDS == ANCHOR_TAB_ABCN_PHASES,
             "a discovery event must span one ABCN phase cycle");
/* Longest ABCN airtime, rounded up to whole ms: 41 + 48 B DL block = 89 B
 * (~1.15 ms at PLEN_256/850k) -> 2 (ruling R11; was 1 for 41 + 16 B). */
#define ABCN_AIR_MS         2u

/* The ONE place the CAP start is summed. TWR cell: beacon + guard + the ABCN
 * region. BLINK cell: no ABCN region, so the CAP follows the guard directly
 * (BLINK offsets are unchanged by proto 7). All offsets from the superframe
 * start (the gateway beacon's RMARKER, ~= bcn_rx_ms of a gateway beacon). */
#define T_CAP_START_MS        (T_BEACON_MS + T_GUARD_MS + T_ABCN_MS)
#define T_CAP_START_BLINK_MS  (T_BEACON_MS + T_GUARD_MS)
/* First CFP slot: after the CAP and its trailing guard. */
#define T_CFP_START_MS        (T_CAP_START_MS + (uint32_t)N_CAP * T_MINISLOT_MS + T_GUARD_MS)
#define T_CFP_START_BLINK_MS  (T_CAP_START_BLINK_MS + (uint32_t)N_CAP * T_MINISLOT_MS + T_GUARD_MS)

/* ---- DW3000 RX/TX timing (re-used from initiator) ---- */
#define POLL_TX_TO_RESP_RX_DLY_UUS   1000U
#define RESP_RX_TIMEOUT_UUS          2000U
#define PRE_TIMEOUT                   128U

/* Raw DW3000 ticks per UUS. Same value uwb_ss_initiator.c uses (65536 = 512
 * chip periods / 128, exact -- see CLAUDE.md (ANCLA) "UUS_TO_DWT_TIME is
 * 65536 here"). A private copy rather than a shared include: this file has
 * no other dependency on uwb_ss_initiator.h's internals. */
#define UUS_TO_DWT_TIME              65536ULL

/* Milliseconds to UUS, exact: 1 UUS = 512/499.2 MHz, so 1 ms = 1000 *
 * 499.2/512 = 975 UUS on the nose -- no rounding, no float. This is what lets
 * the BLINK's DTU-deferred TX offset (Task 1 of
 * docs/superpowers/plans/2026-08-30-blink-slotted-mac.md) be computed from
 * the SAME millisecond slot arithmetic the ms-clock sleep used, rather than
 * a separately-derived UUS budget that could disagree with it. */
#define MS_TO_UUS(ms)                ((uint32_t)(ms) * 975u)

/* ---- BLINK slot pitch (Task 5, blink-slotted MAC) -------------------------
 * Mirrors ANCLA's src/blink_sched.h blink_sched_slot_ns() -- one BLINK's
 * airtime plus its slot guard -- without pulling mac_budget.h onto this
 * build (see blink_slot_for_seat()'s comment below for why). Deliberately
 * NOT T_SLOT_MS + T_GUARD_MS: those are the TWR slot pitch (8 + 1 ms, was 24 + 1),
 * sized for a full 4-anchor ranging exchange, and reusing them here by
 * mistake would place blink slot k at k * 25 ms instead of k * ~1.43 ms --
 * for any seat_id past the first few, an offset outside the superframe
 * entirely. The design doc calls this exact mistake out by name (section
 * "El offset en tiempo... no reusar los nombres de constante de TWR").
 *
 * BLINK_FRAME_AIRTIME_NS: SHR (1032 symbols * 1017.63 ns) + PHR (19 bits) +
 * (BLINK_FRAME_LEN=14 + 2 FCS) * 8 bits, all at 850 kbps -- the same
 * mac_frame_ns(&frozen_phy, 14) ANCLA's blink_sched.c calls, evaluated by
 * hand since this file has no mac_budget.h to call it from. Matches
 * CLAUDE.md's own measured "~1.223 ms" BLINK airtime and
 * tests/mac_budget/test_mac_budget.c's CHECK_NEAR(..., 1223135, ...) on the
 * anchor side exactly -- re-derive by hand (or read that test's output) if
 * BLINK_FRAME_LEN or the PHY contract ever changes.
 *
 * BLINK_SLOT_GUARD_UUS: the SAME provisional value ANCLA's blink_sched.h
 * carries (200 UUS, PROVISIONAL -- see that header's own comment and
 * docs/superpowers/specs/2026-08-30-blink-slotted-mac-design.md section
 * 1.2). Kept in lockstep by inspection until Task 2's hardware jitter
 * measurement replaces both copies with a derived number.
 *
 * BLINK_SLOT_PITCH_UUS folds both into UUS (ns * 1000 / 1025641, the same
 * ns<->UUS conversion MAC_UUS_PS encodes on the anchor side) so it can join
 * the existing MS_TO_UUS() / UUS_TO_DWT_TIME pipeline below rather than
 * inventing a second unit system. All of this is compile-time constant
 * arithmetic; only the multiplication by a runtime seat_id happens at
 * runtime. */
#define BLINK_FRAME_AIRTIME_NS   1223135u
#define BLINK_SLOT_GUARD_UUS      200u
#define BLINK_SLOT_PITCH_UUS                                                \
    (((BLINK_FRAME_AIRTIME_NS + (BLINK_SLOT_GUARD_UUS * 1000000u / 975u))   \
      * 1000u) / 1025641u)

/* The BLINK slot for a given seat_id: the identity, valid because
 * BLINK_N_SLOTS (134 on the gateway's current geometry) exceeds
 * GW_MAX_SEATS (128) -- see
 * docs/superpowers/specs/2026-08-30-blink-slotted-mac-design.md section 1.1.
 * Mirrors ANCLA's src/blink_sched.h blink_sched_slot_index() body exactly,
 * inlined here rather than copied as a header: the rest of blink_sched.h
 * pulls in mac_budget.h's whole airtime model, which this tag build has no
 * other use for and no host-test harness to keep honest. If
 * blink_sched_slot_index() ever stops being the identity, this must change
 * with it -- diff the two functions, not just their names. */
static inline uint8_t blink_slot_for_seat(uint8_t seat_id)
{
    return seat_id;
}

/* ---- Downlink window (tag downlink config, spec §3/§5.4) -------------------
 * After a KEEPALIVE in a BLINK cell the tag listens up to UWB_DL_WINDOW_US from
 * the START of its KEEPALIVE TX for a CONFIG_SET. ka/blink times below are both
 * measured from the beacon RX, with the SAME constants the BLINK arm uses:
 *   ka_tx_us    = (T_CAP_START_BLINK_MS + mslot * T_MINISLOT_MS) * 1000
 *   blink_tx_us = ((fixed_offset_ms * 975 + seat * BLINK_SLOT_PITCH_UUS) * 1026)/1000
 * (975 UUS per ms; 1 UUS = 1.0256 us, 1026/1000 rounds up). In a BLINK cell
 * mslot is 0 or 1, so ka_tx_us <= 5000 and blink_tx_us >= 12000 + seat*1.4 ms,
 * i.e. the window always fits; uwb_dl_window_fits() stays the guard. */
#define US_PER_MS_X1000_UUS   1026u   /* us per 1000 UUS, rounded up */

/* CAP frames (JOIN/KEEPALIVE/ALERT) not sent because their mini-slot instant
 * had passed (uwb_net_cap_tx_due()); shown by `dl`. Runner thread writes. */
static volatile uint32_t cap_late_cnt;

/* Counters for the `pwr dl` command; written by the runner only. */
static volatile uint32_t dl_rx_cnt, dl_skip_cnt, dl_bad_cnt;

/* ---- Relay downlink (TWR cell, plan 4: ABCN DL blocks + the GDL frame) -----
 * Counters and a snapshot for the `dl` command. Runner thread writes, the BT RX
 * thread reads advisory values (aligned words, no lock). */
static volatile uint32_t rdl_listen_cnt;   /* DL-listen superframes ("attempts") */
static volatile uint32_t rdl_grant_cnt;    /* relayed GRANTs fed to the FSM (incl. refreshes) */
static volatile uint32_t rdl_cfg_cnt;      /* relayed CONFIGs applied */
static volatile uint32_t rdl_bad_cnt;      /* DL blocks that did not frame / bad CONFIGs */
static volatile uint32_t rdl_pin_drop_cnt; /* pins dropped by UWB_NET_PIN_KA_MISS_MAX */
static volatile uint8_t  rdl_pin_slot = 0xFFu;   /* pinned tx_slot, 0xFF = not pinned */
static volatile uint8_t  rdl_ka_miss;
static volatile uint32_t rdl_wait_sf;

/* What one superframe's DL listen found for this tag: the first relayed GRANT
 * (every relay repeats the same element) and the last CONFIG. */
struct dl_pend {
    bool                 grant;
    struct twr_dl_grant  g;
    bool                 cfg;
    struct twr_dl_config c;
};
/* Cycle counter at the start of the last uwb_radio_tx_cap() TX. */
static volatile uint32_t last_tx_cyc;

/* Rung of the coverage ladder at and above which discovery is suppressed
 * entirely (design §5.3): the passive ABCN listen would hold the receiver open
 * until T_CAP_START_MS for anchors that are, by definition, not there. */
#define SCAN_QUIET_RUNG           2U

/* ---- Anchor table (fed by the ABCNs heard in the superframe's ABCN region) ----
 * The single table shared by discovery (writer) and slot ranging (reader);
 * both run on the runner thread only, so no lock. It replaces the old anchor
 * pool (EMA of CIR power + quality): the level is now this tag's own RX level
 * of each ABCN, see anchor_tab.c. An anchor is evicted after
 * ANCHOR_TAB_EVICT_ROUNDS (2 x ABCN_PHASES) consecutive discovery rounds
 * without hearing it: a phased anchor is silent by design in between. */
static struct anchor_tab atab;
/* The minimum that makes a round "enough" is UWB_NET_MIN_ANCHORS (uwb_net.h),
 * the same symbol the FSM compares n_anchors against. A private copy here is
 * what let this file's sweep gate and the FSM disagree about whether the tag
 * was making progress. */
/* Receive buffer of the superframe-sync/discovery loop: holds the largest
 * frame it can see, a 125 B ABCN (the FCS is read separately, see
 * uwb_radio_rx_beacon()). Static because the runner stack is only
 * RUNNER_STACK bytes. */
static uint8_t      sync_rx_buf[TWR_ABCN_MAX_LEN > UWB_FRAME_MAX_LEN
                                ? TWR_ABCN_MAX_LEN : UWB_FRAME_MAX_LEN];

/* Current superframe-sync source (gateway beacon or an anchor's ABCN) and its
 * RX level; `ab` command and the narrow-window extension read it. Runner
 * thread writes, BT RX thread reads advisory values. */
static struct sf_sync_src sync_src;
static bool               sync_src_valid;
static int16_t            sync_src_lvl = ANCHOR_TAB_LEVEL_UNKNOWN;
/* Counters for `ab`. */
static volatile uint32_t  ab_rx_total;     /* ABCN frames accepted by the RX loop */
static volatile uint8_t   ab_heard_last;   /* anchors heard in the last passive round */
static volatile uint8_t   ab_tab_n;        /* valid entries after that round */
/* Source address of the multi-poll of the next slot; set by runner_fn. */
static uint16_t     sweep_src_addr;
/* Result of the last multi-poll, kept for the POS7 publish: the anchors that
 * answered (and made it into pos_meas[]), and the full polled list with its
 * per-index range in mm (MPOLL_RANGE_NONE for a silent anchor) for RAW. Runner
 * thread only. */
static uint16_t     sweep_used[MPOLL_MAX];
static uint16_t     sweep_polled[MPOLL_MAX];
static uint16_t     sweep_range_mm[MPOLL_MAX];
static uint8_t      sweep_n_polled;
/* Discover-vs-sweep decision and its state. Pure and host-tested in
 * uwb_net.c/tests/uwb_net -- it used to be three file-scope variables and an
 * inline condition here, and in that shape it latched the tag out of ranging
 * for good after a single short sweep. See struct uwb_sweep_gate. */
static struct uwb_sweep_gate sweep_gate;

/* ---- Position filter ------------------------------------------------------
 * Tightly-coupled EKF over the raw ranges. Owned by the runner thread and
 * touched from nowhere else, so it needs no lock.
 * See spec/2026-08-22-position-filtering-design.md. */
static struct pos_ekf     ekf;
static struct pos_ekf_cfg ekf_cfg;
static uint32_t           last_fix_ms;
static bool               have_last_fix;

/* ---- Runner thread parameters ---- */
#define RUNNER_PRIO    2
#define RUNNER_STACK   2048

K_THREAD_STACK_DEFINE(runner_stack, RUNNER_STACK);
static struct k_thread runner_tid;

/* ---- Tier-change request (set from motion / ISR context) ---- */
static volatile uwb_tier_t  pending_tier;
static volatile bool        tier_pending;

/* Raw motion state from the LIS2HH12 INT1 handler. Kept raw rather than
 * pre-mapped to a tier because uwb_net_tier_filter() owns the state change
 * (two states, MOVING/STATIC, with a static-hold timer), and it needs the
 * edge, not the conclusion. */
static volatile bool        motion_moving;
static volatile bool        motion_edge;

/* Beacon scheduler + coverage ladder. File-static rather than locals in
 * runner_fn so the `pwr sched` / `pwr scan` diagnostics can read them. Written
 * only by the runner thread and read from the BT RX thread; every field read
 * out is a single aligned 32-bit or 8-bit word and the values are advisory, so
 * no lock is taken. */
static struct beacon_sched  sched;
static struct scan_backoff  backoff;

/* ---- EUI stored at start ---- */
static uint8_t runner_eui[UWB_FRAME_EUI_LEN];

/* ---- Layer-1 power saving flag ---- */
static volatile bool dw_sleep_enabled = true;

static volatile bool force_fast;

void uwb_net_runner_force_fast(bool on)
{
    force_fast = on;
    uwb_net_runner_wake();     /* apply it now, not after a skip */
}

bool uwb_net_runner_force_fast_get(void) { return force_fast; }

void uwb_radio_set_sleep_enabled(bool en) { dw_sleep_enabled = en; }
bool uwb_radio_sleep_enabled(void)        { return dw_sleep_enabled; }

/* ---- Interruptible sleep / wake signal (design §4.5) ---- */
static K_SEM_DEFINE(runner_wake, 0, 1);
static volatile bool force_full_window;

void uwb_net_runner_wake(void)
{
    /* Two parts, and both are needed. The semaphore shortens a sleep that is
     * in progress right now; the sticky flag carries the request across a give
     * that landed while an exchange was in flight (where there was no sleep to
     * shorten and the drain at the top of the loop discards the give). Without
     * the flag, a HELP raised mid-sweep would still wait a whole skip for its
     * beacon. */
    force_full_window = true;
    k_sem_give(&runner_wake);
}


/* =========================================================================
 * uwb_radio_ops implementation
 * ========================================================================= */

uint32_t uwb_radio_now_ms(void)
{
    return k_uptime_get_32();
}

bool uwb_radio_sleep_until(uint32_t wake_ms)
{
    int32_t rem = (int32_t)(wake_ms - k_uptime_get_32());

    if (rem <= 0) {
        return false;
    }
    /* Wait on the wake signal rather than k_sleep(): once the runner skips
     * whole superframes, a plain sleep would make a motion edge or a HELP
     * press wait out the entire skip -- up to 60 s at the IDLE tier. For an
     * emergency button that is a defect, not a latency figure (design §4.5). */
    return k_sem_take(&runner_wake, K_MSEC(rem)) == 0;
}

void uwb_radio_sleep_until_strict(uint32_t wake_ms)
{
    int32_t rem = (int32_t)(wake_ms - k_uptime_get_32());

    if (rem > 0) {
        k_sleep(K_MSEC(rem));
    }
}

/* See uwb_radio_ops.h. Set only on a successful RX below, never cleared on a
 * timeout/error -- a stale value from an earlier frame is safer than an
 * invented one, and every caller that cares reads it immediately after the
 * RX that set it (see the BLINK TX site in runner_fn()). */
static uint64_t last_rx_ts40;

uint64_t uwb_radio_last_rx_ts40(void)
{
    return last_rx_ts40;
}

#ifdef CONFIG_TAG_MPOLL_TRACE
/* Set when a frame's data has been read, cleared when the receiver is armed
 * again: the delta between the two is the ABCN path's RX -> re-armed time. */
static bool trace_rearm_pending;
#endif

/* The receiver was armed by the discovery loop right after it read the level
 * of an ABCN, before the (slow) parse/table/log work, so the next
 * uwb_radio_rx_beacon() must not arm it again: a second dwt_rxenable() on a
 * receiver that may already be inside the next frame would restart it. Set and
 * cleared on the runner thread only; the discovery loop clears it on exit. */
static bool rx_prearmed;

/*
 * Enable DW3000 RX and wait up to timeout_ms for a frame.
 * Returns frame length on success, -ETIMEDOUT on timeout, -EIO on RX error.
 */
int uwb_radio_rx_beacon(uint8_t *buf, size_t buf_len, uint32_t timeout_ms)
{
    /* Beacon window: no hardware RX/preamble timeout; the kernel timeout in
     * wait_event() is the only gate.  ss_twr_fn leaves RESP_RX_TIMEOUT_UUS
     * (2 ms) armed, which would fire before any beacon arrives. */
    if (rx_prearmed) {
        /* Already listening, timeouts and mask as set below on the previous
         * call (nothing touched them since). A frame that arrived meanwhile is
         * latched in SYS_STATUS and wait_event() picks it up. */
        rx_prearmed = false;
    } else {
        dwt_setrxtimeout(0);
        dwt_setpreambledetecttimeout(0);
        dwt_setinterrupt(INT_RX_PHASE, 0, DWT_ENABLE_INT_ONLY);
        dwt_rxenable(DWT_START_RX_IMMEDIATE);
#ifdef CONFIG_TAG_MPOLL_TRACE
        if (trace_rearm_pending) {
            trace_rearm_pending = false;
            TRACE_T(MPT_AB_REARM);
        }
#endif
    }

    irq_evt_t evt = wait_event(K_MSEC(timeout_ms));

    if (evt != EVT_RXFCG) {
        dwt_writesysstatuslo(SYS_STATUS_ALL_RX_TO | SYS_STATUS_ALL_RX_ERR);
        return -ETIMEDOUT;
    }
    TRACE_T(MPT_AB_RX_DET);

    /* Read before dwt_readrxdata()/status clear: this is the RX timestamp
     * register, not the data FIFO, so ordering against those two does not
     * matter here -- what matters is capturing it before any OTHER RX event
     * (the very next uwb_radio_rx_beacon() call, from anywhere) overwrites
     * it. */
    {
        uint8_t ts[5];

        dwt_readrxtimestamp(ts);
        last_rx_ts40 = 0;
        for (int i = 4; i >= 0; i--) {
            last_rx_ts40 = (last_rx_ts40 << 8) | ts[i];
        }
    }
    TRACE_T(MPT_AB_RD_TS);

    uint16_t flen = dwt_getframelength();   /* includes 2-byte FCS */

    if (flen <= FCS_LEN || (flen - FCS_LEN) > (uint16_t)buf_len) {
        dwt_writesysstatuslo(DWT_INT_RXFCG_BIT_MASK);
        return -EIO;
    }

    uint16_t dlen = (uint16_t)(flen - FCS_LEN);
    dwt_readrxdata(buf, dlen, 0);
    TRACE_T(MPT_AB_RD_DATA);
    dwt_writesysstatuslo(DWT_INT_RXFCG_BIT_MASK);
#ifdef CONFIG_TAG_MPOLL_TRACE
    trace_rearm_pending = true;   /* the next rxenable closes this sequence */
#endif
    return (int)dlen;
}

/*
 * Transmit a frame in a CAP mini-slot.
 * `minislot` is the zero-based mini-slot index (Aloha, each T_MINISLOT_MS
 * wide); `cap_start_ms` is the CAP start in the uwb_radio_now_ms() clock.
 * The TX goes out at the ABSOLUTE instant cap_start_ms + minislot *
 * T_MINISLOT_MS (strict sleep: the grid is shared with other tags). It used to
 * be a relative k_sleep from "now", so any lateness before it (a listen that
 * ran to the CAP start, the FSM, the DL feed) shifted every mini-slot, and
 * mini-slot 3 could land in CFP slot 0 (Task 13 review I1). If the instant has
 * already passed by more than UWB_CAP_TX_SLACK_MS the frame is NOT sent:
 * -ETIME, counted; the caller retries in a later CAP.
 */
int uwb_radio_tx_cap(const uint8_t *buf, size_t len, uint32_t cap_start_ms,
                     uint8_t minislot)
{
    const uint32_t at_ms = cap_start_ms + (uint32_t)minislot * T_MINISLOT_MS;

    uwb_radio_sleep_until_strict(at_ms);
    if (!uwb_net_cap_tx_due(uwb_radio_now_ms(), at_ms)) {
        cap_late_cnt++;
        return -ETIME;
    }

    dwt_writetxdata((uint16_t)len, (uint8_t *)(uintptr_t)buf, 0);
    dwt_writetxfctrl((uint16_t)(len + 2U), 0, 0);   /* +2 for FCS */
    dwt_setinterrupt(DWT_INT_TXFRS_BIT_MASK, 0, DWT_ENABLE_INT_ONLY);
    last_tx_cyc = k_cycle_get_32();
    dwt_starttx(DWT_START_TX_IMMEDIATE | DWT_RESPONSE_EXPECTED);

    irq_evt_t evt = wait_event(K_MSEC(50));

    if (evt != EVT_TXFRS) {
        dwt_writesysstatuslo(SYS_STATUS_ALL_RX_TO | SYS_STATUS_ALL_RX_ERR);
        return -EIO;
    }

    return 0;
}

/* CAP start of this superframe: after the ABCN region in a TWR cell; a BLINK
 * cell has no ABCN region (T_CAP_START_BLINK_MS, unchanged by proto 7). */
static uint32_t cap_start_ms(uint32_t sf0_ms, bool blink)
{
    return sf0_ms + (blink ? T_CAP_START_BLINK_MS : T_CAP_START_MS);
}

/*
 * RX level (dB x10) of the frame just received, from the CIA diagnostics, or
 * ANCHOR_TAB_LEVEL_UNKNOWN. Must be called right after uwb_radio_rx_beacon()
 * returned and before any further RX is armed (the registers describe the LAST
 * frame). Only when the ISR's status snapshot says CIADONE: without it the
 * figures are stale or zero and the level would be a lie. dwt_isr() clears
 * CIADONE before it calls the callback, so the snapshot the callback takes
 * (uwb_last_rx_status()) is the only place it is still visible.
 */
static int16_t last_frame_level(void)
{
    int16_t l;

    if (!(uwb_last_rx_status() & DWT_INT_CIADONE_BIT_MASK)) {
        return ANCHOR_TAB_LEVEL_UNKNOWN;
    }
    /* Two register reads instead of the whole diagnostics block (T2). */
    if (uwb_read_level_min(&l) == 0) {
        return l;
    }
    return ANCHOR_TAB_LEVEL_UNKNOWN;
}

/* Close a passive discovery round: evict silent anchors, publish the counters
 * for `ab` and return how many anchors a multi-poll would address (<= 4). */
static int discovery_round_end(void)
{
    uint16_t sel[MPOLL_MAX];
    uint8_t  heard = 0, valid = 0;

    anchor_tab_round_end(&atab);
#ifdef CONFIG_TAG_MPOLL_TRACE
    LOG_INF("ROUND end t=%u", uwb_radio_now_ms());
#endif
    for (int i = 0; i < ANCHOR_TAB_MAX; i++) {
        if (atab.e[i].valid) {
            valid++;
            if (atab.e[i].seen) {
                heard++;
            }
        }
    }
    ab_heard_last = heard;
    ab_tab_n      = valid;
    return (int)anchor_tab_select(&atab, sel);
}

/*
 * One multi-poll of the best (up to) 4 anchors of the table. Fills `out` with
 * one pos_meas per anchor that answered and returns the count (0 when nothing
 * was selected or the exchange failed).
 * Also records the statistics (`mp`), and leaves the polled list with its
 * per-index ranges in sweep_polled[]/sweep_range_mm[] (RAW publish) and the
 * answered anchors in sweep_used[] (same order as `out`).
 */
static int anchor_sweep(struct pos_meas *out, size_t max)
{
    uint16_t sel[MPOLL_MAX];
    uint8_t  n_sel = anchor_tab_select(&atab, sel);

    sweep_n_polled = 0;
    if (n_sel == 0) {
        return 0;
    }

    struct mpoll_resp rsp[MPOLL_MAX];

    if (uwb_mpoll_exchange(sweep_src_addr, sel, n_sel, uwb_mpoll_gap_get(), rsp) < 0) {
        uwb_mpoll_note(n_sel, 0);
        return 0;
    }

    uint8_t ok_mask = 0;

    for (uint8_t i = 0; i < n_sel; i++) {
        sweep_polled[i]   = sel[i];
        sweep_range_mm[i] = rsp[i].ok ? mpoll_range_to_mm(rsp[i].range_m)
                                      : MPOLL_RANGE_NONE;
        if (rsp[i].ok) {
            ok_mask |= (uint8_t)(1u << i);
        }
    }
    sweep_n_polled = n_sel;
    uwb_mpoll_note(n_sel, ok_mask);

    /* One dz for every anchor: all anchors are ceiling-mounted at one height.
     * Read once per exchange -- it can change under us from the BT RX thread
     * via `pos z`, and a fix built from two different dz values would be
     * incoherent. */
    const float dz = pos_cfg_dz_m();
    size_t      n  = 0;

    for (uint8_t i = 0; i < n_sel && n < max; i++) {
        float ax, ay;

        if (!rsp[i].ok || !anchor_tab_pos_m(&atab, sel[i], &ax, &ay)) {
            continue;
        }
        out[n].x       = ax;
        out[n].y       = ay;
        out[n].dz      = dz;
        out[n].range_m = rsp[i].range_m;
        sweep_used[n]  = sel[i];
        n++;
    }

    return (int)n;
}

/* Anchors that answered the last exchange, whether or not their position is
 * known: RAW publishes ranges only and needs no coordinates. */
static uint8_t sweep_answered(void)
{
    uint8_t c = 0;

    for (uint8_t i = 0; i < sweep_n_polled; i++) {
        if (sweep_range_mm[i] != MPOLL_RANGE_NONE) {
            c++;
        }
    }
    return c;
}

/* POS7 flags from the runner's own state. */
static uint8_t p7_flags(void)
{
    return (uint8_t)((motion_moving ? TWR_POS_F_MOVING : 0u) |
                     (tag_alert_active() ? TWR_POS_F_ALERT : 0u));
}

int uwb_radio_discover(struct pos_meas *out, size_t max)
{
    uint16_t sel[MPOLL_MAX];

    /* Discovery is passive since proto 7 and runs inside the beacon RX of
     * runner_fn(); this op (no caller) just reports what the table holds. */
    ARG_UNUSED(out); ARG_UNUSED(max);
    return (int)anchor_tab_select(&atab, sel);
}

int uwb_radio_sweep(struct pos_meas *out, size_t max)
{
    return anchor_sweep(out, max);
}

/* =========================================================================
 * DW3000 SLEEP / WAKE helpers (used by runner only; gated by dw_sleep_enabled)
 * ========================================================================= */

static void dw_enter_sleep(void)
{
    decaIrqStatus_t s = decamutexon();
    /* mode: DWT_PGFCAL re-enables the receiver on wake (per the DW3 SDK
     *       tx_sleep examples — "added to make sure receiver is re-enabled on
     *       wake").  Without it the RX is dead after wake → RESCAN miss.
     * wake: DWT_PRES_SLEEP preserves SLEEP_EN; wake on WAKEUP pin and CS;
     *       DWT_SLEEP selects SLEEP (config retained) over deep sleep. */
    dwt_configuresleep(DWT_CONFIG | DWT_PGFCAL,
                       DWT_PRES_SLEEP | DWT_WAKE_CSN | DWT_WAKE_WUP |
                       DWT_SLEEP | DWT_SLP_EN);
    /* DWT_DW_IDLE_RC: clear auto-INIT2IDLE so the chip parks in the stable
     * IDLE_RC state on wake instead of auto-transitioning RC->PLL.  This makes
     * dwt_checkidlerc() deterministic and lets dwt_restoreconfig() run on a
     * settled clock; the auto RC->PLL race was corrupting the RX config on an
     * occasional wake, killing the receiver permanently (RESCAN miss after a
     * few minutes).  The next dwt_rxenable() brings the device up to IDLE_PLL. */
    dwt_entersleep(DWT_DW_IDLE_RC);
    decamutexoff(s);
}

static void dw_wake(void)
{
    wakeup_device_with_io();   /* WAKEUP-pin pulse (>=500 us); no mutex needed */
    k_msleep(2);               /* settle: INIT_RC -> IDLE_RC (ref: Sleep(2)) */

    decaIrqStatus_t s = decamutexon();
    /* Make sure the device is in IDLE_RC before touching config. */
    for (int i = 0; i < 50 && !dwt_checkidlerc(); i++) {
        k_busy_wait(100);
    }
    /* Restore the configuration not auto-restored from AON.  In driver 6.0.7
     * this is the equivalent of the newer SDK's dwt_restore_common() +
     * dwt_restore_txrx().  Paired with DWT_PGFCAL in dwt_configuresleep, this
     * re-enables the receiver on wake.  SPI stays at the operating (fast) rate,
     * as in the DW3 SDK tx_sleep examples. */
    dwt_restoreconfig();

    /* Re-arm the external LNA. dwt_setlnapamode() configures DW3000 GPIOs as
     * EXTRXE outputs, and that GPIO mode is not part of what AON restores or
     * what dwt_restoreconfig() covers -- so without this the front end is live
     * only until the first dw_enter_sleep(), i.e. dead for the entire session
     * in the very mode we ship. Cheap to re-apply unconditionally; the
     * alternative is depending on undocumented behaviour of a precompiled
     * driver. RX-only front end: no PA on this board. Must mirror the
     * init-time call in uwb.c exactly. */
    dwt_setlnapamode(DWT_LNA_ENABLE);

    /* Same reasoning for the CIA diagnostic logging: without it the
     * ipatovPower/AccumCount read as zero and the discovery round reports every
     * anchor's level as unknown. Must mirror uwb.c. */
    dwt_configciadiag(DW_CIA_DIAG_LOG_ALL);

    /* Re-apply the runner-owned TWR params + antenna delays. */
    dwt_setrxaftertxdelay(POLL_TX_TO_RESP_RX_DLY_UUS);
    dwt_setrxtimeout(RESP_RX_TIMEOUT_UUS);
    dwt_setpreambledetecttimeout(PRE_TIMEOUT);

    uint16_t tx, rx;
    cal_get_ant_dly(&tx, &rx);
    dwt_settxantennadelay(tx);
    dwt_setrxantennadelay(rx);
    decamutexoff(s);
}

/* One DL block (an anchor ABCN's or the gateway's GDL frame) into `p`. The
 * whole block is validated by dl_rx_scan() before anything is taken. */
static void dl_feed(struct dl_pend *p, const uint8_t *dl, uint8_t dl_len,
                    uint16_t my_addr, bool want_grant)
{
    struct dl_rx_out o[4];
    int n = dl_rx_scan(dl, dl_len, runner_eui, my_addr, want_grant, o, 4);

    if (n < 0) {
        rdl_bad_cnt++;
        return;
    }
    for (int i = 0; i < n; i++) {
        if (o[i].kind == DL_RX_GRANT && !p->grant) {
            p->grant = true;
            p->g     = o[i].grant;
        } else if (o[i].kind == DL_RX_CONFIG) {
            p->cfg = true;
            p->c   = o[i].config;
        }
    }
}

/* =========================================================================
 * Runner thread
 * ========================================================================= */

static void runner_fn(void *p1, void *p2, void *p3)
{
    ARG_UNUSED(p1); ARG_UNUSED(p2); ARG_UNUSED(p3);

    struct uwb_net_ctx ctx;

    uwb_net_init(&ctx, runner_eui);

    /* beacon_track and beacon_sched are complementary, not alternatives:
     * beacon_track runs the ACQUIRING->TRACKING acquisition FSM and gets the
     * tag locked on a full-window listen; beacon_sched then keeps it locked
     * across skips of tens of superframes using a long-baseline period
     * estimate. Merging them would put an acquisition FSM and an extrapolator
     * with completely different failure modes behind one set of state. */
    struct beacon_track bt;
    beacon_track_reset(&bt, T_SUPERFRAME_MS, BT_GUARD_MS, BT_WARMUP_N, BT_EMA_SHIFT);
    beacon_sched_reset(&sched, T_SUPERFRAME_MS);
    scan_backoff_reset(&backoff);
    uwb_sweep_gate_init(&sweep_gate);
    bool radio_asleep = false;   /* tracks whether the DW3000 is in deep sleep */
    uint8_t sync_miss_run = 0;   /* consecutive superframes with no sync frame */

    /* DW3000 callbacks and timing — must be set before the loop.
     * The initiator thread (ss_twr_fn) also calls dwt_setcallbacks; the runner
     * starts later (called from main after uwb_ss_initiator_start), so this
     * re-application is intentional: the runner owns the radio during ranging. */
    dwt_setrxaftertxdelay(POLL_TX_TO_RESP_RX_DLY_UUS);
    dwt_setrxtimeout(RESP_RX_TIMEOUT_UUS);
    dwt_setpreambledetecttimeout(PRE_TIMEOUT);

    while (1) {
        /* Drain any wake given while the previous superframe's exchange was in
         * flight. It could not shorten anything then, and left pending it
         * would abort an unrelated skip an iteration or two later. The intent
         * is not lost: force_full_window is sticky and tier_pending latches
         * the motion edge separately. */
        k_sem_reset(&runner_wake);

        /* 0. Offer the radio to a waiting claimant. This is the only point in
         * the superframe with no exchange in flight, and the handover contract
         * says we leave the radio awake and idle. */
        if (uwb_radio_request_pending()) {
            if (radio_asleep) { dw_wake(); radio_asleep = false; }
            dwt_forcetrxoff();
            /* dwt_forcetrxoff() can leave RX-abort/error bits asserted. Clear
             * them here or the *other* thread's first wait_event() would see
             * them via port_CheckEXT_IRQ() -> process_deca_irq() and dispatch a
             * spurious EVT_RXERR against an exchange it never started. */
            dwt_writesysstatuslo(SYS_STATUS_ALL_RX_TO | SYS_STATUS_ALL_RX_ERR);

            /* Blocks until the claimant releases -- unless the claim was
             * withdrawn in between, in which case it returns false at once and
             * the radio never left us. */
            if (uwb_radio_yield()) {
                /* Seconds may have passed and the antenna delays may have
                 * changed. Re-establish everything the claimant could have
                 * disturbed. */
                dwt_setrxaftertxdelay(POLL_TX_TO_RESP_RX_DLY_UUS);
                dwt_setrxtimeout(RESP_RX_TIMEOUT_UUS);
                dwt_setpreambledetecttimeout(PRE_TIMEOUT);

                uint16_t rtx, rrx;
                cal_get_ant_dly(&rtx, &rrx);
                dwt_settxantennadelay(rtx);
                dwt_setrxantennadelay(rrx);

                /* The arrival prediction is stale after that long off the air.
                 * A narrow window aimed at a dead instant would miss repeatedly
                 * and trip RESCAN, so go back to ACQUIRING. That costs
                 * BT_WARMUP_N superframes of full-window RX, which is why it is
                 * gated on an actual handover. */
                beacon_track_reset(&bt, T_SUPERFRAME_MS, BT_GUARD_MS,
                                   BT_WARMUP_N, BT_EMA_SHIFT);
                /* Same argument, only stronger for the long-baseline
                 * estimate: its phase reference is seconds old and its
                 * baseline now spans a gap in which the tag heard nothing. */
                beacon_sched_reset(&sched, T_SUPERFRAME_MS);
                sync_src_valid = false;
            }
        }

        /* 1. Tier. An explicit uwb_net_set_tier() still overrides directly;
         * motion goes through the §6.2 hysteresis filter, which must be
         * evaluated every superframe and not only on an edge -- the
         * SLOW -> IDLE demotion is a timeout, not an edge. */
        if (tier_pending) {
            struct uwb_net_event mev = {
                .kind     = UWB_EV_MOTION,
                .req_tier = (uint8_t)pending_tier,
            };
            uwb_net_handle(&ctx, &mev);
            tier_pending = false;
        }

        if (motion_edge) {
            motion_edge = false;
            if (motion_moving) {
                /* A tag leaving or entering a building is always in motion, so
                 * an activity edge is a far better predictor of a coverage
                 * change than elapsed time is (design §5.2). */
                scan_backoff_motion(&backoff);
            }
        }

        {
            /* `pwr fast on`: filter as if moving, so the hold never expires. */
            uwb_tier_t want = uwb_net_tier_filter(&ctx, motion_moving || force_fast,
                                                  uwb_radio_now_ms());
            if (want != ctx.tier) {
                struct uwb_net_event tev = {
                    .kind     = UWB_EV_MOTION,
                    .req_tier = (uint8_t)want,
                };
                uwb_net_handle(&ctx, &tev);
                /* beacon_sched is deliberately NOT reset here, in either
                 * direction. Its period estimate and phase reference are
                 * properties of the gateway's clock, not of our tier, and a
                 * longer skip is exactly when the long baseline is worth most
                 * -- throwing it away would force the widest window at the
                 * moment the narrowest is needed. A short baseline already
                 * widens its own window, so growing the skip is safe with
                 * whatever estimate exists. */
            }
        }

        /* 2. Listen for THE beacon, discarding cross-traffic.  In TRACKING the
         * beacon tracker predicts arrival and we sleep the radio until just
         * before it, then arm a short window; in ACQUIRING we listen the whole
         * superframe (as before) to (re)lock.  uwb_radio_rx_beacon() returns on
         * the FIRST frame of any type, so the re-arm loop keeps waiting through
         * cross-traffic until the real beacon or the deadline. */
        bool     bt_narrow;
        uint32_t bt_arm_ms, bt_window_ms;
        uint32_t eff_skip = 1u;      /* superframes this window skips over */
        beacon_track_plan(&bt, &bt_narrow, &bt_arm_ms, &bt_window_ms);

        bool scanning = (ctx.state == UWB_ST_SCAN);

        if (scanning) {
            /* Out of coverage there is no prediction to aim at: the probe is
             * always a full superframe and the ladder owns how often it runs. */
            bt_narrow = false;
        } else if (bt_narrow && beacon_sched_have_ref(&sched)) {
            /* Locked. Hand the prediction to the long-baseline scheduler,
             * which may skip whole superframes; beacon_track's single-
             * superframe plan is only used until that reference exists. */
            /* In a BLINK cell the cadence is the gateway-configured period of
             * the current state (MOVING = FAST); TWR keeps the tier table,
             * with the STATIC skip capped (uwb_net_effective_skip(), T6). */
            uint16_t lskip = ctx.blink_mode
                ? uwb_dl_listen_skip(&ctx.dl, ctx.tier == UWB_TIER_FAST)
                : uwb_net_effective_skip(&ctx, ctx.tier);
            beacon_sched_plan(&sched, lskip,
                              &bt_arm_ms, &bt_window_ms, &eff_skip);
        }

        /* A wake request (motion edge or HELP press) buys one full-window
         * listen: the prediction it interrupted is no longer the one we want
         * to aim at, and a wasted full-window re-sync is the correct price for
         * an emergency press. */
        if (force_full_window) {
            force_full_window = false;
            bt_narrow = false;
            eff_skip  = 1u;
        }

        /* Passive discovery (proto 7, spec §5.5): there is no 0xE2 any more.
         * On a discovery superframe the beacon RX stays open past the first
         * sync frame, until T_CAP_START_MS, and every ABCN heard in the ABCN
         * region goes to the anchor table. A superframe is a discovery one
         * when: the tag has just joined or is retrying (UWB_ST_DISCOVER), or
         * it is ranging and the sweep gate says the anchor list is due for a
         * refresh (uwb_sweep_gate_rediscover_due(): never discovered, 60 s
         * elapsed, or the last sweep ranged < UWB_NET_MIN_ANCHORS -- the
         * gate's latch fix is kept: a round records its count through
         * uwb_sweep_gate_discovered()). Never in a BLINK cell (no ABCN region),
         * out of coverage, or while the coverage ladder is high (design §5.3). */
        bool want_discover = false;

        if (!scanning && !blink_cfg_enabled() &&
            scan_backoff_rung(&backoff) < SCAN_QUIET_RUNG) {
            if (ctx.state == UWB_ST_DISCOVER) {
                want_discover = true;
            } else if (ctx.state == UWB_ST_RANGING &&
                       uwb_sweep_gate_rediscover_due(&sweep_gate,
                                                     uwb_radio_now_ms())) {
                want_discover = true;
            }
        }

        /* Downlink listen (plan 4, ruling R5): after a JOIN (TWR cell) and in
         * the UWB_NET_RELAY_GRANT_WAIT_SF superframes after a pinned tag's
         * KEEPALIVE, receive over the WHOLE ABCN region -- every ABCN slot and
         * the gateway's GDL slot -- exactly like a discovery superframe (H2:
         * adjacent ABCN slots are heard with the early re-arm), and feed every
         * DL block to dl_rx. Decided before the RX, like want_discover.
         * want_grant: a JOINING tag waits for its GRANT, a pinned one for the
         * gateway's refresh (UWB_NET_PIN_KA_MISS_MAX). */
        const bool want_dl = !scanning && !blink_cfg_enabled() &&
                             uwb_net_dl_listen_due(&ctx);
        const bool want_region = want_discover || want_dl;
        const bool dl_want_grant = (ctx.state == UWB_ST_JOINING) || ctx.pinned;
        const uint16_t dl_my_addr = (ctx.state == UWB_ST_JOINING) ? 0u : ctx.short_addr;
        struct dl_pend dlp;

        memset(&dlp, 0, sizeof(dlp));
        if (want_dl) {
            rdl_listen_cnt++;
        }

        /* The narrow window is centred on the predicted superframe start. If
         * the current sync source is an ABCN, its frame ends offset_us later
         * (plus its airtime), so stretch the END of the window to cover it
         * (the start stays, so an earlier -- better -- source is still heard).
         * A gateway source has offset 0: nothing to add. */
        if (bt_narrow && sync_src_valid && sync_src.offset_us > 0u) {
            bt_window_ms += (sync_src.offset_us + 999u) / 1000u
                          + ABCN_AIR_MS + T_GUARD_MS;
        }

        if (scanning) {
            /* Sleep out the ladder's probe interval with the radio still in
             * deep sleep -- but only if it actually is asleep, so the first
             * probe after boot (and every probe in bench mode, where
             * dw_sleep_enabled is false and the radio never sleeps) happens
             * immediately instead of 10 s late. A wake signal here cuts the
             * wait short, which is exactly what a motion edge or a HELP press
             * should do out of coverage. */
            uint32_t probe_ms = (dw_sleep_enabled && radio_asleep)
                              ? scan_backoff_next_ms(&backoff) : 0u;

            if (probe_ms > DW_WAKE_GUARD_MS) {
                (void)uwb_radio_sleep_until(uwb_radio_now_ms()
                                            + probe_ms - DW_WAKE_GUARD_MS);
            }
        } else if (bt_narrow) {
            /* Sleep (radio stays in deep sleep) until just before the predicted
             * beacon, leaving DW_WAKE_GUARD_MS for the wake to settle. A wake
             * signal here abandons the narrow window: the instant we were
             * aiming at is no longer the one we are waiting for. */
            if ((int32_t)(bt_arm_ms - DW_WAKE_GUARD_MS - uwb_radio_now_ms()) > 0) {
                if (uwb_radio_sleep_until(bt_arm_ms - DW_WAKE_GUARD_MS)) {
                    force_full_window = false;
                    bt_narrow = false;
                    eff_skip  = 1u;
                }
            }
        }

        if (radio_asleep) { dw_wake(); radio_asleep = false; }

        uint32_t bcn_deadline = bt_narrow
            ? (bt_arm_ms + bt_window_ms)
            : (uwb_radio_now_ms() + T_SUPERFRAME_MS + T_BEACON_MS + T_ABCN_MS);

        uint32_t bcn_rx_ms = 0;   /* superframe START in the ms clock (see below) */
        /* The sync frame's own 40-bit RX timestamp moved back to the superframe
         * start, for the BLINK's DTU-deferred TX (Task 1 of
         * docs/superpowers/plans/2026-08-30-blink-slotted-mac.md).
         * Captured immediately on the frame that matched -- see
         * uwb_radio_last_rx_ts40()'s contract: the hardware register is
         * overwritten by the next RX, and there IS another RX between here
         * and the BLINK TX site below whenever UWB_ACT_SEND_JOIN also fires
         * this superframe (it listens for a GRANT), so this must be read now,
         * not lazily where it is used. */
        uint64_t beacon_rx_ts40 = 0;

        /* Result of the sync frame (the FIRST frame sf_sync_classify() accepts:
         * the gateway's 0xE5 or any anchor's ABCN). Parsed here, inside the
         * loop, because a discovery superframe keeps receiving into the same
         * buffer afterwards. */
        bool     sync_ok     = false;
        uint8_t  proto_ver   = 0;
        uint32_t frame_ctr   = 0;
        uint16_t slot_map[UWB_FRAME_N_CFP];
        uint8_t  n_slots     = 0;
        bool     sync_is_gw  = false;
        bool     disc_listened = false;
        int      disc_n      = 0;

        if (want_discover) {
            anchor_tab_round_begin(&atab);
        }

        rx_stats_arm();
        for (;;) {
            int32_t rem = (int32_t)(bcn_deadline - uwb_radio_now_ms());
            if (rem <= 0) {
                break;
            }
            int len = uwb_radio_rx_beacon(sync_rx_buf, sizeof(sync_rx_buf),
                                          (uint32_t)rem);
            if (len <= 0) {
                continue;   /* timeout/error: the deadline test ends the loop */
            }
            uint32_t rx_now = uwb_radio_now_ms();

            struct sf_sync_src fs;
            uint32_t           fc = 0;

            int crc = sf_sync_classify(sync_rx_buf, (size_t)len, &fs, &fc);

            if (crc == SF_SYNC_GDL) {
                /* The gateway's downlink frame (hop-0 ABCN in the GDL slot):
                 * never a sync source, only its DL block is read. */
                if (want_dl) {
                    struct twr_abcn gab;
                    uint16_t        gsrc = 0;
                    const uint8_t  *gdl = NULL;
                    uint8_t         gdl_len = 0;

                    if (twr_abcn_parse(sync_rx_buf, (size_t)len, &gsrc, &gab,
                                       &gdl, &gdl_len) == 0 && gdl_len > 0u) {
                        dl_feed(&dlp, gdl, gdl_len, dl_my_addr, dl_want_grant);
                    }
                }
                continue;
            }
            if (crc != 0) {
                continue;   /* cross-traffic */
            }

            int16_t lvl = ANCHOR_TAB_LEVEL_UNKNOWN;

            if (fs.hop >= 1u) {
                struct twr_abcn ab;
                uint16_t        asrc = 0;
                const uint8_t  *adl = NULL;
                uint8_t         adl_len = 0;

                /* Level first: nothing may arm another RX before this read. */
                lvl = last_frame_level();
                TRACE_T(MPT_AB_RD_DIAG);
                if (want_region) {
                    /* Discovery keeps listening to the end of the ABCN region
                     * (the loop goes round again whatever this frame is): arm
                     * the receiver NOW, before the parse, table update and
                     * RTT log below, so the next ABCN slot (~0.93 ms behind
                     * this one) is not missed while they run. Transactions
                     * between "frame received" and here: timestamp, frame
                     * length, data, status clear (all in
                     * uwb_radio_rx_beacon()) plus the two level registers.
                     * The loop's exit forces the receiver off. */
                    dwt_rxenable(DWT_START_RX_IMMEDIATE);
                    rx_prearmed = true;
#ifdef CONFIG_TAG_MPOLL_TRACE
                    trace_rearm_pending = false;
                    TRACE_T(MPT_AB_REARM);
#endif
                }
                ab_rx_total++;
                if (want_region &&
                    twr_abcn_parse(sync_rx_buf, (size_t)len, &asrc, &ab,
                                   &adl, &adl_len) == 0) {
                    if (want_discover) {
                        anchor_tab_heard(&atab, asrc, ab.hop, ab.tx_offset_hi32,
                                         ab.x_mm, ab.y_mm, ab.z_mm, lvl);
                    }
                    if (want_dl && adl_len > 0u) {
                        dl_feed(&dlp, adl, adl_len, dl_my_addr, dl_want_grant);
                    }
#ifdef CONFIG_TAG_MPOLL_TRACE
                    LOG_INF("ABCN a=%04x h=%u lvl=%d off=%u dl=%u t=%u", asrc, ab.hop, lvl,
                            (unsigned)ab.tx_offset_hi32, (unsigned)adl_len,
                            uwb_radio_now_ms());
#endif
                }
            }

            /* Adopt the better source (or the first one). The same address
             * refreshes its level/offset. A worse source heard first still
             * synchronises this superframe, it just is not remembered. */
            if (!sync_src_valid || fs.addr == sync_src.addr ||
                sf_sync_better(&fs, lvl, &sync_src, sync_src_lvl)) {
                sync_src       = fs;
                sync_src_lvl   = lvl;
                sync_src_valid = true;
            }

            if (sync_ok) {
                continue;   /* discovery listen: only the table wanted this one */
            }

            if (fs.hop == 0u) {
                /* Gateway beacon: the slot map still comes from it. */
                if (len != UWB_FRAME_LEN_BEACON ||
                    uwb_frame_parse_beacon(sync_rx_buf, (size_t)len,
                                           &proto_ver, &frame_ctr,
                                           slot_map, &n_slots) != 0) {
                    continue;
                }
                sync_is_gw = true;
            } else {
                /* An ABCN carries no slot map and no proto_ver byte of its own
                 * (its codec is the proto-7 one): in_map is false and the tag
                 * does not range in this superframe, but keeps its sync. */
                proto_ver  = UWB_NET_PROTO_VER;
                frame_ctr  = fc;
                n_slots    = 0;
                sync_is_gw = false;
            }

            sync_ok    = true;
            bcn_rx_ms  = sf_sync_start_ms(rx_now, &fs);
            beacon_rx_ts40 = uwb_radio_last_rx_ts40();
            if (fs.offset_us > 0u) {
                /* 1 us = 63897.6 DTU; the 40-bit device time wraps. */
                uint64_t back = (uint64_t)fs.offset_us * 63898ULL;

                beacon_rx_ts40 = (beacon_rx_ts40 - back) & 0xFFFFFFFFFFULL;
            }

            if (!want_region) {
                break;
            }
            /* Discovery / downlink superframe: keep listening through the
             * ABCN region, GDL slot included. It ends one guard BEFORE the
             * CAP start (the GDL slot ends ~23.3 ms after the beacon RMARKER,
             * 26 ms still covers it), leaving the guard for the RX stop, the
             * FSM and the DL feed before a CAP TX at its absolute instant
             * (Task 13 review I1). */
            bcn_deadline = bcn_rx_ms + T_CAP_START_MS - T_GUARD_MS;
        }

        rx_prearmed = false;   /* never carry a pre-arm out of the listen loop */

        if (want_region && sync_ok) {
            /* The receiver may still be armed (the loop ended on the deadline,
             * not on a frame): stop it before any TX. */
            dwt_forcetrxoff();
            dwt_writesysstatuslo(SYS_STATUS_ALL_RX_TO | SYS_STATUS_ALL_RX_ERR);
        }
        if (want_discover && sync_ok) {
            disc_n = discovery_round_end();
            disc_listened = true;
            uwb_sweep_gate_discovered(&sweep_gate, uwb_radio_now_ms(),
                                      (uint8_t)(disc_n > 0 ? disc_n : 0));
        }

        /* Superframe start, the origin of every offset below (CAP, slots).
         * Previously `t0_ms = now` right after the beacon, which is the same
         * thing for a gateway beacon with no discovery listen. */
        uint32_t sf0_ms = sync_ok ? bcn_rx_ms : uwb_radio_now_ms();

        /* 3. Build the event. */
        struct uwb_net_event ev = { 0 };

        if (sync_ok) {
            ev.kind          = UWB_EV_BEACON;
            ev.proto_ver     = proto_ver;
            ev.frame_counter = frame_ctr;
            if (sync_is_gw) {
                int slot_idx = uwb_frame_beacon_find_addr(slot_map, n_slots,
                                                          ctx.short_addr);

                ev.in_map    = (slot_idx >= 0);
                ev.map_slot  = (slot_idx >= 0) ? (uint8_t)slot_idx : 0;
            }
            sync_miss_run = 0;
            rx_stats_beacon();
            /* The gateway's frame counter is what makes a long skip
             * self-correcting: it tells the tag exactly how many
             * superframes actually elapsed, so the period estimate is
             * validated against ground truth at every wake rather than
             * left to drift. An ABCN copies its parent's counter, so it
             * serves the same purpose. */
            beacon_sched_observe(&sched, bcn_rx_ms, frame_ctr);
            if (eff_skip <= 1u) {
                beacon_track_beacon(&bt, bcn_rx_ms);
            }
            /* Across a skip the gap to the previous arrival is K x P, and
             * beacon_track's EMA assumes *consecutive* superframes -- one
             * skipped window would push its period estimate to thousands
             * of milliseconds. It is not used for prediction here
             * (beacon_sched owns that once it has a reference); its only
             * remaining job is the ACQUIRING->TRACKING lock, which this
             * beacon has already satisfied. So leave it untouched rather
             * than poison it. A miss clears both, and the re-lock then
             * happens at skip 1 where the EMA is valid again. */
        } else {
            ev.kind = UWB_EV_BEACON_MISS;
            rx_stats_miss();
            beacon_track_miss(&bt);
            beacon_sched_miss(&sched);
            /* Two misses in a row: the source's slot is not worth aiming the
             * window at any more; the next full-window listen picks one. */
            if (++sync_miss_run >= 2u) {
                sync_src_valid = false;
            }
        }

        /* The alert is orthogonal to beacon sync: fill it in on every event,
         * BEACON or BEACON_MISS alike, before handing the event to the FSM.
         * uwb_net_handle()'s emission rule decides whether this superframe's
         * state actually earns UWB_ACT_SEND_ALERT. */
        ev.alert_pending = tag_alert_pending();   /* HELP or CANCELLING: not _active() */

        /* TDoA transmit mode, refreshed every superframe from the persisted
         * setting so `blink on|off` takes effect on the next cadence slot
         * without a reboot. Default false = today's TWR sweep, bit for bit. */
        ctx.blink_mode = blink_cfg_enabled();

        /* Coverage ladder. The alert pin goes on first so the failure below is
         * a no-op while a HELP stands -- an emergency is exactly when the tag
         * should be trying hardest to find a network. A beacon in *any* state
         * means we are in coverage, so the reset is not conditioned on SCAN;
         * only the climb is, since a miss inside RANGING is already handled by
         * UWB_NET_MISS_MAX. */
        scan_backoff_alert(&backoff, ev.alert_pending);
        if (ev.kind == UWB_EV_BEACON) {
            scan_backoff_reset(&backoff);
        } else if (scanning) {
            scan_backoff_fail(&backoff);
        }

        /* Relayed downlink found by this superframe's listen, fed BEFORE the
         * beacon event: a relayed GRANT confirms a JOIN (so the beacon does not
         * send another one), and a pinned tag's refresh must be counted before
         * the beacon that may close its KEEPALIVE window (uwb_net.c accepts
         * either order, this one is the natural one). */
        uint32_t dl_act = 0;

        if (dlp.grant) {
            struct uwb_net_event gev;

            dl_rx_grant_event(&dlp.g, &gev);
            rdl_grant_cnt++;
            dl_act = uwb_net_handle(&ctx, &gev);
        }
        if (dlp.cfg) {
            struct uwb_config_set cs;
            int eff = -EINVAL;

            if (dl_rx_config_set(&dlp.c, &cs) == 0) {
                eff = uwb_dl_apply(&ctx.dl, &cs, tag_alert_active(),
                                   tag_alert_epoch());
                /* Plan 5: the exact 100 ms periods (the superframe pair the
                 * apply took is only their clamped view); the reservation's
                 * STATIC ratio comes from them. */
                uint16_t m100, s100;

                if (eff >= 0 && dl_rx_config_p100(&dlp.c, &m100, &s100) == 0) {
                    (void)uwb_dl_set_p100(&ctx.dl, m100, s100);
                }
            }
            if (eff < 0) {
                rdl_bad_cnt++;
            } else {
                /* Periods are in force for the next superframe; the next
                 * KEEPALIVE reports them (it is the ack, D10). */
                rdl_cfg_cnt++;
                if (eff == UWB_DL_EFF_CANCEL) {
                    tag_alert_cancel();
                } else if (eff == UWB_DL_EFF_IDENTIFY) {
                    tag_ui_identify(UWB_IDENTIFY_MS);
                }
            }
            /* Final review I1: fed whatever the apply said. The gateway sent
             * it to our live seat, so for a pinned tag (valid reservation) it
             * is the refresh, pushed instead of the GRANT refresh. */
            struct uwb_net_event cev;

            dl_rx_config_event(&dlp.c, &cev);
            uwb_net_handle(&ctx, &cev);
        }

        const bool was_pinned = ctx.pinned;
        uint32_t act = uwb_net_handle(&ctx, &ev) | dl_act;

        if (was_pinned && !ctx.pinned && ctx.state == UWB_ST_JOINING) {
            /* UWB_NET_PIN_KA_MISS_MAX windows without a GRANT refresh: the
             * gateway no longer holds the pinned seat. Re-JOIN (act has it). */
            rdl_pin_drop_cnt++;
            twr_log("RESCAN pin\n");
        }
        rdl_pin_slot = ctx.pinned ? ctx.tx_slot : 0xFFu;
        rdl_ka_miss  = ctx.pin_ka_miss;
        rdl_wait_sf  = uwb_net_dl_wait_sf(&ctx);

        /* Suppress ranging while the antenna delays are uncalibrated. Seat
         * maintenance survives, so the tag stays on the network and is ready
         * for a `cal <mm>` command. */
        act = uwb_net_gate_actions(act, cal_is_valid());

        /* 4. Execute actions. */

        if (act & UWB_ACT_SEND_JOIN) {
            uint8_t join_buf[UWB_FRAME_LEN_JOIN];
            int jlen = uwb_frame_join_build(join_buf, sizeof(join_buf),
                                            runner_eui,
                                            (uint8_t)ctx.req_tier);
            if (jlen > 0) {
                /* Pick a random mini-slot (0 .. N_CAP-1) for Aloha. */
                uint8_t mslot = (uint8_t)(sys_rand32_get() % N_CAP);
                int jtx = uwb_radio_tx_cap(join_buf, (size_t)jlen,
                                           cap_start_ms(sf0_ms, ctx.blink_mode), mslot);

                /* Listen briefly for a GRANT addressed to our EUI -- unless
                 * the JOIN never went out (too late for its mini-slot): then
                 * there is no GRANT to wait for and no GRANT_MISS to report;
                 * the FSM stays JOINING and the next beacon JOINs again,
                 * without using up a retry. */
                uint8_t grant_buf[UWB_FRAME_LEN_GRANT];
                int glen = (jtx == -ETIME) ? -ETIME
                         : uwb_radio_rx_beacon(grant_buf, sizeof(grant_buf),
                                               (uint32_t)N_CAP * T_MINISLOT_MS + T_GUARD_MS);

                struct uwb_net_event gev = { 0 };
                if (glen == UWB_FRAME_LEN_GRANT &&
                    uwb_frame_is_grant(grant_buf, (size_t)glen)) {

                    uint8_t  geui[UWB_FRAME_EUI_LEN];
                    uint16_t gaddr = 0;
                    uint8_t  gslot = 0, gtier = 0;
                    uint16_t glease = 0;

                    if (uwb_frame_parse_grant(grant_buf, (size_t)glen,
                                              geui, &gaddr, &gslot,
                                              &gtier, &glease) == 0 &&
                        memcmp(geui, runner_eui, UWB_FRAME_EUI_LEN) == 0) {

                        gev.kind         = UWB_EV_GRANT;
                        gev.g_short_addr = gaddr;
                        gev.g_slot       = gslot;
                        gev.g_tier       = gtier;
                        gev.g_lease      = glease;
                    } else {
                        gev.kind = UWB_EV_GRANT_MISS;
                    }
                } else {
                    gev.kind = UWB_EV_GRANT_MISS;
                }
                /* Defensive: this re-OR happens after the first gate, so any
                 * action it introduces would bypass it. Today a GRANT only
                 * yields UWB_ACT_RUN_DISCOVER, which the gate deliberately
                 * lets through — but the gate belongs on every path that can
                 * add actions, not only on the ones that currently need it. */
                if (jtx != -ETIME) {
                    act |= uwb_net_gate_actions(uwb_net_handle(&ctx, &gev), cal_is_valid());
                }
            }
        }

        if (act & UWB_ACT_SEND_KEEPALIVE) {
            uint8_t ka_buf[UWB_FRAME_LEN_KEEPALIVE];
            int klen = uwb_frame_keepalive_build(ka_buf, sizeof(ka_buf),
                                                 ctx.short_addr,
                                                 (uint8_t)ctx.req_tier,
                                                 /* SEAT id: a stable identity
                                                  * for the gateway to check,
                                                  * not this superframe's slot. */
                                                 ctx.seat_id,
                                                 ctx.dl.moving_sf,
                                                 ctx.dl.static_sf,
                                                 ctx.dl.act_seq);
            if (klen > 0) {
                /* BLINK cell: mini-slot 0 or 1 only, so the CONFIG_SET window
                 * ends before the tag's own BLINK (spec §3). */
                uint8_t mslot = (uint8_t)(sys_rand32_get() %
                                          (ctx.blink_mode ? 2u : (uint32_t)N_CAP));
                int txr = uwb_radio_tx_cap(ka_buf, (size_t)klen,
                                           cap_start_ms(sf0_ms, ctx.blink_mode), mslot);

                if (txr == -ETIME) {
                    /* Not sent: undo the optimistic renewal, the next beacon
                     * asks again (and a pinned tag's window is not counted). */
                    uwb_net_keepalive_unsent(&ctx);
                }

                if (txr == 0 && ctx.blink_mode) {
                    uint32_t ka_tx_us = ((uint32_t)T_CAP_START_BLINK_MS
                                         + (uint32_t)mslot * T_MINISLOT_MS) * 1000u;
                    uint32_t fixed_ms = T_CFP_START_BLINK_MS;
                    uint32_t blink_uus = MS_TO_UUS(fixed_ms)
                        + (uint32_t)blink_slot_for_seat(ctx.seat_id)
                          * BLINK_SLOT_PITCH_UUS;
                    uint32_t blink_tx_us =
                        (blink_uus * US_PER_MS_X1000_UUS) / 1000u;

                    if (!uwb_dl_window_fits(ka_tx_us, blink_tx_us)) {
                        dl_skip_cnt++;
                    } else {
                        /* Window ends UWB_DL_WINDOW_US after the START of the
                         * KEEPALIVE TX; rx_beacon() takes whole ms and each
                         * re-arm gets whatever is left (rounded up, covered by
                         * the 2 ms arm margin). */
                        for (;;) {
                            uint32_t el_us = k_cyc_to_us_floor32(
                                k_cycle_get_32() - last_tx_cyc);
                            if (el_us >= UWB_DL_WINDOW_US) {
                                break;
                            }
                            uint32_t to_ms =
                                (UWB_DL_WINDOW_US - el_us + 999u) / 1000u;
                            uint8_t dl_buf[UWB_FRAME_MAX_LEN];
                            int dlen = uwb_radio_rx_beacon(dl_buf, sizeof(dl_buf),
                                                           to_ms);
                            if (dlen < 0) {
                                continue;   /* timeout/error: loop re-checks time */
                            }
                            if (dlen != UWB_FRAME_LEN_CONFIG_SET ||
                                !uwb_frame_is_config_set(dl_buf, (size_t)dlen)) {
                                continue;   /* cross-traffic */
                            }
                            uint16_t cdest = 0;
                            struct uwb_config_set cs;
                            if (uwb_frame_parse_config_set(dl_buf, (size_t)dlen,
                                                           &cdest, &cs) != 0) {
                                dl_bad_cnt++;
                                continue;
                            }
                            if (cdest != ctx.short_addr) {
                                continue;   /* for another tag */
                            }
                            int eff = uwb_dl_apply(&ctx.dl, &cs,
                                                   tag_alert_active(),
                                                   tag_alert_epoch());
                            if (eff < 0) {
                                dl_bad_cnt++;
                                continue;
                            }
                            dl_rx_cnt++;
                            if (eff == UWB_DL_EFF_CANCEL) {
                                tag_alert_cancel();
                            } else if (eff == UWB_DL_EFF_IDENTIFY) {
                                tag_ui_identify(UWB_IDENTIFY_MS);
                            }
                            struct uwb_net_event cev = { .kind = UWB_EV_CONFIG };
                            uwb_net_handle(&ctx, &cev);
                            break;
                        }
                    }
                }
            }
        }

        /* Placed after JOIN/KEEPALIVE and before RUN_DISCOVER/RUN_SWEEP: the
         * action word is a bitmask evaluated top to bottom in one pass, so
         * position in this function *is* the priority. This keeps a pending
         * alert from ever delaying the sweep's slot-start deadline (and vice
         * versa), and ensures it runs before UWB_ACT_SLEEP -- an alert that
         * loses the race to sleep would wait a whole superframe to go out.
         * No uwb_radio_owner claim and no new wait_event() caller: the runner
         * already owns the radio here, exactly like position_publish7(). */
        if (act & UWB_ACT_SEND_ALERT) {
            struct uwb_alert a;
            uint32_t now = uwb_radio_now_ms();

            if (tag_alert_frame_due(&a, ctx.short_addr, now)) {
                uint8_t abuf[UWB_FRAME_LEN_ALERT];
                int alen = uwb_frame_alert_build(abuf, sizeof(abuf), ctx.short_addr, &a);

                if (alen > 0) {
                    uint8_t mslot = (uint8_t)(sys_rand32_get() % N_CAP);

                    /* Too late for its mini-slot: not sent, not marked sent,
                     * so it goes out in the next CAP. */
                    if (uwb_radio_tx_cap(abuf, (size_t)alen,
                                         cap_start_ms(sf0_ms, ctx.blink_mode),
                                         mslot) != -ETIME) {
                        tag_alert_sent(now);
                    }
                }
            }
        }

        /* Discovery is suppressed while the coverage ladder has climbed:
         * the passive ABCN listen would hold the receiver open for
         * anchors that, at rung >= 2, have been absent for two minutes
         * (design §5.3). Belt and braces in practice -- UWB_ACT_RUN_DISCOVER
         * is only emitted from DISCOVER/RANGING, and any beacon resets the
         * ladder -- but the suppression is cheap and the alternative is a
         * listen into an empty room. */
        if (scan_backoff_rung(&backoff) >= SCAN_QUIET_RUNG) {
            act &= ~UWB_ACT_RUN_DISCOVER;
        }

        if (act & UWB_ACT_RUN_DISCOVER) {
            /* The round itself ran (or not) inside the beacon RX above: the
             * ABCN region is over by the time the FSM speaks. If this
             * superframe did not listen (the FSM only just entered DISCOVER,
             * e.g. on a GRANT or a short sweep) there is nothing to report;
             * the state is DISCOVER so the NEXT superframe listens. */
            if (disc_listened) {
                struct uwb_net_event dev = {
                    .kind      = UWB_EV_DISCOVERED,
                    .n_anchors = (uint8_t)(disc_n > 0 ? disc_n : 0),
                };
                uwb_net_handle(&ctx, &dev);
            }
        }

        /* TDoA BLINK. Emitted in place of the sweep, in the same CFP slot and
         * under the same slot-start deadline -- uwb_net.c raises exactly one
         * of the two bits, never both, so this block and the sweep below are
         * mutually exclusive by construction.
         *
         * Placed before UWB_ACT_RUN_SWEEP and before UWB_ACT_SLEEP for the
         * reason the alert block states: the action word is a bitmask
         * evaluated top to bottom and position in this function IS the
         * priority.
         *
         * No sweep-gate / re-discovery branch here: a blinking tag does not
         * need an anchor list at all -- it neither polls nor solves. It stays
         * in UWB_ST_RANGING because nothing emits UWB_EV_SWEPT, which is the
         * only path back to DISCOVER; that is correct for TDoA, and the seat
         * protocol (JOIN/GRANT/KEEPALIVE) is untouched either way. */
        if (act & UWB_ACT_SEND_BLINK) {
            /* DTU-deferred TX from the beacon's own RMARKER, not a ms-clock
             * sleep to it -- Task 1 of
             * docs/superpowers/plans/2026-08-30-blink-slotted-mac.md.
             * Deliberately the SAME slot arithmetic slot_start used (still
             * ctx.tx_slot, not seat_id -- that is Task 5), only expressed in
             * UUS/DTU against the radio's own clock instead of milliseconds
             * against the kernel's: this task changes HOW the TX is timed,
             * not WHERE the slot falls. */
            /* Fixed part (beacon + its guard + the whole CAP; a BLINK cell has
             * no ABCN region, so T_CFP_START_BLINK_MS, not T_CFP_START_MS) stays in
             * whole milliseconds, exactly like the sweep's slot_start below.
             * The per-seat part uses the BLINK slot pitch, NOT tx_slot's
             * TWR pitch -- see the BLINK_SLOT_PITCH_UUS block above for why
             * conflating the two would place the TX outside the superframe.
             * seat_id, not tx_slot: a BLINK cell assigns airtime by seat
             * identity (Task 5 of
             * docs/superpowers/plans/2026-08-30-blink-slotted-mac.md). */
            uint32_t fixed_offset_ms = T_CFP_START_BLINK_MS;
            uint32_t offset_uus = MS_TO_UUS(fixed_offset_ms)
                + (uint32_t)blink_slot_for_seat(ctx.seat_id) * BLINK_SLOT_PITCH_UUS;
            uint64_t offset_ticks = (uint64_t)offset_uus * UUS_TO_DWT_TIME;

            /* KNOWN GAP, not fixed here: T_BEACON_MS/T_GUARD_MS/T_MINISLOT_MS
             * are rounded UP to whole milliseconds (a TWR-era choice, ~12 ms
             * of charged overhead against ANCLA's precise ~8.16 ms model),
             * which was harmless against a 24 ms TWR slot pitch and is NOT
             * harmless against a ~1.39 ms BLINK pitch: ANCLA's own
             * BLINK_N_SLOTS=134 already leaves under 0.5 ms of superframe
             * slack (191.35 ms of blink slots in a 191.84 ms usable CFP), so
             * this ~3.8 ms of extra rounding pushes the top few seat ids
             * (roughly 132-133) past the 200 ms superframe boundary before
             * their own TX. Left as a known limit rather than re-deriving
             * these three TWR constants here, which would also move the
             * sweep and beacon-prediction paths that share them. Revisit
             * once Task 2's hardware jitter measurement is in and
             * BLINK_SLOT_GUARD_UUS is no longer provisional -- either
             * tighten these constants or accept a slightly-lower admissible
             * seat ceiling on the tag side than gw_core enforces. */
            /* Register format: bits [39:8] of the 40-bit device time, same
             * >>8 the tag's own DS-TWR example (examples/uwb_ds_initiator.c)
             * already uses for dwt_setdelayedtrxtime(). */
            uint32_t tx_at = (uint32_t)((beacon_rx_ts40 + offset_ticks) >> 8);

            blink_publish(ctx.short_addr, ev.alert_pending, motion_moving,
                          tx_at);

            /* A blinking tag solves nothing, so it HAS no recent fix: say so,
             * rather than leaving the last TWR fix looking current. Without
             * this, toggling `blink off` after a long session hands
             * pos_ekf_predict() a dt_s spanning the whole blink period (see
             * the dt_s computation in the sweep branch below), which is a
             * meaningless predict step over a gap where the tag was not
             * tracking at all. Clearing it is not a workaround -- have_last_fix
             * false is the accurate state here.
             *
             * The sweep GATE is deliberately left alone. Nothing calls
             * uwb_sweep_gate_swept() in this mode, so `last_sweep_n` stays as
             * the last TWR cycle left it and returning to TWR can spend one
             * cycle in re-discovery. That is benign and arguably right: after a
             * long blink session the anchor list really is stale. */
            have_last_fix = false;
        }

        if (act & UWB_ACT_RUN_SWEEP) {
            if (uwb_sweep_gate_rediscover_due(&sweep_gate, uwb_radio_now_ms())) {
                /* Re-discovery owns this cycle; no position fix. Do NOT send
                 * UWB_EV_DISCOVERED to the FSM -- that event is only valid in
                 * UWB_ST_DISCOVER state.
                 *
                 * The round was passive and already happened in this
                 * superframe's ABCN region (want_discover used the same gate
                 * before the RX), and uwb_sweep_gate_discovered() recorded its
                 * count there. That recording is load-bearing, not
                 * bookkeeping: without it the sweep count the gate is gated on
                 * stays short, so re-discovery repeats every superframe, no
                 * sweep ever runs, hence no UWB_EV_SWEPT, hence no fall back
                 * to UWB_ST_DISCOVER and no way to refresh the count (the
                 * latch fixed in uwb_net.c). If the gate is due here without a
                 * round (the interval expired between the pre-RX test and
                 * now), this cycle is skipped and the next one listens. */
            } else {
                /* Sleep until our CFP slot start. A pinned tag (relayed
                 * GRANT, R6) reads no slot map: its tx_slot is the reserved
                 * slot from the GRANT, kept by take_schedule(), and sf0_ms is
                 * the superframe start whether the sync came from the beacon
                 * or an ABCN. */
                /* Plan 5: a 10 Hz reservation holds a second slot of this
                 * superframe (slot_b, half a region later): one sweep per slot.
                 * Decided before the first sweep, whose SWEPT event may move
                 * the FSM. */
                const uint8_t slot2 = uwb_net_second_slot(&ctx);
                const uint8_t slot1 = ctx.tx_slot;

                for (uint8_t pass = 0; pass < (slot2 != 0xFFu ? 2u : 1u); pass++) {
                uint32_t slot_start = sf0_ms
                    + T_CFP_START_MS
                    /* tx_slot, NOT seat_id. This is a TDMA slot offset, and
                     * seat ids run to GW_MAX_SEATS (300) -- using one here
                     * would place the poll far outside the superframe. */
                    + (uint32_t)(pass == 0u ? slot1 : slot2) * (T_SLOT_MS + T_GUARD_MS);

                /* Strict: this is the tag's TDMA slot boundary. Returning
                 * early would put the poll outside the slot and straight into
                 * a neighbour's -- the inter-tag collision T_SLOT_MS exists to
                 * prevent. A motion edge or a HELP press waits the few ms. */
                uwb_radio_sleep_until_strict(slot_start);

                struct pos_meas meas[POS_MAX_ANCHORS];
                sweep_src_addr = ctx.short_addr;
                int n = uwb_radio_sweep(meas, POS_MAX_ANCHORS);

                uwb_sweep_gate_swept(&sweep_gate, (uint8_t)(n > 0 ? n : 0));

                /* Seed the solve from the filter. Gauss-Newton converges more
                 * reliably from the previous fix than from a cold linear
                 * seed, and once the filter is running this is the normal
                 * path -- which is also why the solver's degeneracy check has
                 * to hold with a seed, not just without one. */
                float        seed[2] = { 0.0f, 0.0f };
                const float *seed_p = pos_ekf_get(&ekf, &seed[0], &seed[1],
                                                  NULL, NULL) ? seed : NULL;

                struct pos_result pos;
                const bool raw = uwb_mpoll_raw_get();
                bool solved = false;

                /* RAW mode (`mp raw on`) publishes the ranges unsolved. */
                if (n >= 3 && !raw) {
                    uint32_t t_c = k_cycle_get_32();

                    solved = pos_solve(meas, (size_t)n, seed_p, &pos);
                    uwb_mpoll_note_solve(k_cyc_to_us_floor32(k_cycle_get_32() - t_c));
                }

                /* Run the filter on every sweep that produced ranges, whether
                 * or not the snapshot converged: the gating and the ZUPT are
                 * still meaningful, and skipping the predict would leave dt
                 * wrong for the next one.
                 *
                 * dt is measured, never assumed -- it varies with the tier and
                 * with skipped superframes, which is the whole reason the
                 * filter cannot hardcode a superframe period. */
                uint32_t now  = uwb_radio_now_ms();
                float    dt_s = have_last_fix
                              ? (float)(uint32_t)(now - last_fix_ms) / 1000.0f
                              : 0.0f;

                last_fix_ms   = now;
                have_last_fix = true;

                if (!pos_ekf_get(&ekf, NULL, NULL, NULL, NULL)) {
                    if (solved) {
                        pos_ekf_seed(&ekf, pos.x, pos.y);
                    }
                } else {
                    pos_ekf_predict(&ekf, &ekf_cfg, dt_s, motion_moving);
                    if (n > 0) {
                        (void)pos_ekf_update_ranges(&ekf, &ekf_cfg, meas,
                                                    (size_t)n);
                    }
                    /* The accelerometer is a mode discriminator, not an
                     * inertial sensor: this is the whole of its contribution
                     * besides scheduling the process noise above. */
                    if (!motion_moving) {
                        pos_ekf_zupt(&ekf, &ekf_cfg);
                    }
                    /* Kidnapped tag, or carried while the accelerometer said
                     * still: every range disagreed for reset_after fixes
                     * running, so trust the snapshot over the filter. */
                    if (solved && pos_ekf_needs_reseed(&ekf, &ekf_cfg)) {
                        pos_ekf_seed(&ekf, pos.x, pos.y);
                    }
                }

                /* When a fix is published is deliberately UNCHANGED: still
                 * >= 3 anchors and a converged snapshot solve. The filter
                 * changes the value, not the criteria -- publishing a pure
                 * prediction is a separate decision that should be made
                 * against captured data rather than assumed here.
                 *
                 * residual_m stays the snapshot's. It measures range
                 * consistency, which is what makes it worth reporting; it is
                 * not a statement about the filter's confidence, and it is
                 * evaluated at the snapshot point rather than the filtered
                 * one. */
                if (solved) {
                    float fx, fy;

                    if (pos_ekf_get(&ekf, &fx, &fy, NULL, NULL)) {
                        pos.x = fx;
                        pos.y = fy;
                    }
                    /* sweep_used[i] is index-aligned with meas[i] (both are
                     * filled together in anchor_sweep()), so pos.dropped_idx
                     * indexes it directly. List only the anchors the solve
                     * kept. */
                    uint16_t used[MPOLL_MAX];
                    uint8_t  nu = 0;

                    for (size_t i = 0; i < (size_t)n && i < MPOLL_MAX; i++) {
                        if (i != (size_t)pos.dropped_idx) {
                            used[nu++] = sweep_used[i];
                        }
                    }
                    /* B1: TWR_POS_F_INFO when the FSM wants a TAGINFO
                     * (first fix after a GRANT, answered set changed, or
                     * every UWB_POS_INFO_EVERY fixes). */
                    uint8_t fl = p7_flags();

                    if (uwb_net_pos_info_due(&ctx, used, nu)) {
                        fl |= TWR_POS_F_INFO;
                    }
                    position_publish7(&pos, used, NULL, nu,
                                      ctx.short_addr, fl, &ctx.dl);
                } else if (raw && sweep_answered() >= 3) {
                    uint16_t ans[MPOLL_MAX];
                    uint8_t  na = 0;
                    uint8_t  fl = p7_flags();

                    for (uint8_t i = 0; i < sweep_n_polled; i++) {
                        if (sweep_range_mm[i] != MPOLL_RANGE_NONE) {
                            ans[na++] = sweep_polled[i];
                        }
                    }
                    if (uwb_net_pos_info_due(&ctx, ans, na)) {
                        fl |= TWR_POS_F_INFO;
                    }
                    position_publish7(NULL, sweep_polled, sweep_range_mm,
                                      sweep_n_polled, ctx.short_addr,
                                      fl, &ctx.dl);
                }


                struct uwb_net_event sev = {
                    .kind      = UWB_EV_SWEPT,
                    .n_anchors = (uint8_t)(n > 0 ? n : 0),
                };
                uwb_net_handle(&ctx, &sev);
                }   /* pass: one sweep per reserved slot */
            }
        }

        if (act & UWB_ACT_SLEEP) {
            if (dw_sleep_enabled) {
                /* Deep-sleep the radio; the wake/arm timing is owned by step 2's
                 * beacon-window planner (which sleeps the MCU until just before
                 * the predicted beacon, or wakes immediately for a full listen in
                 * ACQUIRING).  No timed wake here. */
                dw_enter_sleep();
                radio_asleep = true;
            } else {
                (void)uwb_radio_sleep_until(sf0_ms + T_SUPERFRAME_MS);
            }
        }

        if (act & UWB_ACT_TO_SCAN) {
            /* Lost-sync telemetry: seat = gateway reclaimed our lease (CAP
             * keepalive not getting through); miss = >= MISS_MAX consecutive
             * beacons lost. */
            if (ev.kind == UWB_EV_BEACON && !ev.in_map) {
                twr_log("RESCAN seat\n");
            } else {
                twr_log("RESCAN miss\n");
            }
        }
    }
}

/* =========================================================================
 * Public API
 * ========================================================================= */

void uwb_net_set_tier(uwb_tier_t t)
{
    pending_tier = t;
    tier_pending = true;
}

void uwb_net_set_moving(bool moving)
{
    motion_moving = moving;
    motion_edge   = true;
}

bool uwb_net_runner_sched_get(uint32_t *period_q16, uint32_t *window_ms,
                              uint32_t *eff_skip, uint32_t *misses,
                              uint32_t *ok_count, uint32_t *miss_count)
{
    struct uwb_tier_params tp;
    uint32_t win = 0, eff = 0;

    /* The tier here is the parameter set the runner would use next; reading
     * ctx.tier would need the runner's stack frame, so report the FAST row --
     * the diagnostics that matter (period, misses, counters) are tier-free and
     * the window/skip pair is read back per tier with `pwr tier`. */
    uwb_net_get_tier_params(UWB_TIER_FAST, &tp);
    beacon_sched_plan(&sched, tp.listen_skip, NULL, &win, &eff);

    if (period_q16) { *period_q16 = beacon_sched_period_q16(&sched); }
    if (window_ms)  { *window_ms  = win; }
    if (eff_skip)   { *eff_skip   = eff; }
    if (misses)     { *misses     = sched.misses; }
    if (ok_count)   { *ok_count   = sched.ok_count; }
    if (miss_count) { *miss_count = sched.miss_count; }
    return sched.ok_count != 0u || sched.miss_count != 0u;
}

void uwb_net_runner_sched_reset_stats(void)
{
    beacon_sched_stats_reset(&sched);
}

void uwb_net_runner_scan_get(uint8_t *rung, uint32_t *next_ms)
{
    if (rung)    { *rung    = scan_backoff_rung(&backoff); }
    if (next_ms) { *next_ms = scan_backoff_next_ms(&backoff); }
}

size_t uwb_net_runner_stack_unused(void)
{
    size_t unused = 0;

    if (k_thread_stack_space_get(&runner_tid, &unused) != 0) {
        return 0;   /* CONFIG_INIT_STACKS off, or thread not started */
    }
    return unused;
}

void uwb_net_runner_start(const uint8_t eui[8])
{
    memcpy(runner_eui, eui, UWB_FRAME_EUI_LEN);

    /* Before the thread starts, so the first sweep sees a defined filter.
     * r_range in these defaults is the design's ASSUMED range sigma, not a
     * measurement -- the static-soak campaign is what settles it. */
    pos_ekf_cfg_defaults(&ekf_cfg);
    pos_ekf_reset(&ekf);
    have_last_fix = false;

    k_thread_create(&runner_tid, runner_stack,
                    K_THREAD_STACK_SIZEOF(runner_stack),
                    runner_fn, NULL, NULL, NULL,
                    RUNNER_PRIO, 0, K_NO_WAIT);
    /* Named so a fatal error can say which thread died -- see `fault`. */
    k_thread_name_set(&runner_tid, "runner");
}

void uwb_net_runner_dl_get(uint32_t *rx, uint32_t *skip, uint32_t *bad)
{
    if (rx)   { *rx   = dl_rx_cnt; }
    if (skip) { *skip = dl_skip_cnt; }
    if (bad)  { *bad  = dl_bad_cnt; }
}

void uwb_net_runner_rdl_get(struct uwb_rdl_stats *out)
{
    if (out == NULL) {
        return;
    }
    out->grants   = rdl_grant_cnt;
    out->listens  = rdl_listen_cnt;
    out->configs  = rdl_cfg_cnt;
    out->bad      = rdl_bad_cnt;
    out->pin_drop = rdl_pin_drop_cnt;
    out->pin_slot = rdl_pin_slot;
    out->ka_miss  = rdl_ka_miss;
    out->wait_sf  = rdl_wait_sf;
    out->cap_late = cap_late_cnt;
}

void uwb_net_runner_rdl_reset(void)
{
    rdl_grant_cnt    = 0;
    rdl_listen_cnt   = 0;
    rdl_cfg_cnt      = 0;
    rdl_bad_cnt      = 0;
    rdl_pin_drop_cnt = 0;
    cap_late_cnt     = 0;
}

void uwb_net_runner_ab_get(struct uwb_ab_stats *out)
{
    if (out == NULL) {
        return;
    }
    out->src_valid = sync_src_valid;
    out->src_addr  = sync_src.addr;
    out->src_hop   = sync_src.hop;
    out->offset_us = sync_src.offset_us;
    out->tab_n     = ab_tab_n;
    out->heard     = ab_heard_last;
    out->rx_total  = ab_rx_total;
}

void uwb_net_runner_ab_reset(void)
{
    ab_rx_total   = 0;
    ab_heard_last = 0;
}
