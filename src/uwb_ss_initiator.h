#ifndef UWB_SS_INITIATOR_H_
#define UWB_SS_INITIATOR_H_

#include <stdbool.h>
#include <stdint.h>
#include <zephyr/kernel.h>
#include "uwb_net_runner.h"   /* uwb_net_set_tier, uwb_tier_t */
#include "pos_solver.h"
#include "mpoll_core.h"
#include "uwb_dl.h"
#ifdef CONFIG_TAG_MPOLL_TRACE
#include "mpoll_trace_core.h"
#endif

/* Start the interrupt-driven SS-TWR initiator (spawns ranging + BLE threads).
 * Call after uwb_init() has configured the DW3000 PHY. */
void uwb_ss_initiator_start(void);

/* ---- IRQ event type (shared with uwb_net_runner) ---- */
typedef enum {
    EVT_NONE = 0,
    EVT_TXFRS,
    EVT_RXFCG,
    EVT_RXTO,
    EVT_RXERR,
} irq_evt_t;

/* Wait for a DW3000 IRQ event; returns EVT_RXTO on kernel timeout.
 * Enables the IRQ on entry and disables it on return.
 * NOT safe to call concurrently from multiple threads. */
irq_evt_t wait_event(k_timeout_t timeout);

/* SYS_STATUS snapshot the ISR saw when the last good frame arrived
 * (dwt_cb_data_t.status, taken BEFORE dwt_isr() clears the RX-good bits, so it
 * is the only place CIADONE is still visible). Valid right after a wait_event()
 * that returned EVT_RXFCG, until the next RX. */
uint32_t uwb_last_rx_status(void);

/* Reduced RX-level read (two register reads, see uwb_ss_initiator.c). */
int uwb_read_level_min(int16_t *level_dbm10);

/* One multi-poll exchange: a single MPOL (0xE3) addressed to the `n` anchors in
 * `addr[]` (1..MPOLL_MAX, in poll order), each asked to answer at the delay
 * mpoll_delays() gives its index with `gap_us` between responses. Captures up
 * to `n` RESP7 (0xF4) frames by polling SYS_STATUS from the calling thread (DW
 * line masked, immediate RX re-arm after each frame; no SPI from the ISR) and
 * computes one SS-TWR range per anchor that answered.
 *
 * out[0..n-1]: ok=false/range 0 for an anchor that stayed silent. Returns the
 * number that answered, or -errno (-EINVAL bad argument, -EIO the poll could
 * not be sent). Restores the RX timing registers to their pre-exchange values
 * on every exit (uwb_radio_owner PHY-state contract). Runner thread only,
 * inside the tag's own slot, no uwb_radio_owner claim. */
struct mpoll_resp { bool ok; float range_m; };
int uwb_mpoll_exchange(uint16_t my_addr, const uint16_t *addr, uint8_t n,
                       uint16_t gap_us, struct mpoll_resp out[]);

/* Report a fix as a POS7 (0xF3) frame to the reporting anchor, and log the BLE
 * "P:x,y" line. Call from the runner thread only, inside its own CFP slot --
 * it transmits on the DW3000 without a uwb_radio_owner claim, because the
 * runner already owns the radio there.
 *
 * pos != NULL: normal fix, used[0..n_used-1] = the anchors that answered, in
 *   poll order (range_mm is ignored). dest = used[0].
 * pos == NULL: RAW (twr_pos RAW flag, no solve): used[0..n_used-1] = the
 *   POLLED list in poll order and range_mm[i] its range in mm
 *   (mpoll_range_to_mm(), MPOLL_RANGE_NONE for an anchor that stayed silent),
 *   so range_mm[] stays index-aligned with anchors[] as the wire format
 *   requires. dest = the first anchor that answered.
 * flags: TWR_POS_F_MOVING / TWR_POS_F_ALERT from the runner (RAW is added here).
 * dl: the tag's applied periods and act_seq. */
void position_publish7(const struct pos_result *pos, const uint16_t used[MPOLL_MAX],
                       const uint16_t range_mm[MPOLL_MAX], uint8_t n_used,
                       uint16_t src_addr, uint8_t flags, const struct uwb_dl *dl);

/* ---- Multi-poll runtime knobs and statistics (NUS `mp` commands) ----
 * Not persistent. Written by the runner thread, read/changed from the BT RX
 * thread: the statistics are guarded by a spinlock (copy / reset / note), the
 * gap and RAW flag are single aligned loads/stores. */
bool     uwb_mpoll_raw_get(void);
void     uwb_mpoll_raw_set(bool on);
uint16_t uwb_mpoll_gap_get(void);
int      uwb_mpoll_gap_set(uint16_t us);   /* -ERANGE outside MPOLL_GAP_US_MIN..MAX */
/* `mp base <uus>` / `mp rxm <uus>`: delay of the first response (default
 * MPOLL_BASE_UUS) and how long RX is on before its preamble (default 250).
 * -ERANGE outside mpoll_base_ok() / mpoll_rxm_ok(). */
uint16_t uwb_mpoll_base_get(void);
int      uwb_mpoll_base_set(uint16_t uus);
uint16_t uwb_mpoll_rxm_get(void);
int      uwb_mpoll_rxm_set(uint16_t uus);
/* Pointer to the live statistics (plan API); read it only for a quick look. */
const struct mpoll_stats *uwb_mpoll_stats(void);
/* Consistent snapshot, safe from any thread. */
void     uwb_mpoll_stats_get(struct mpoll_stats *out);
void     uwb_mpoll_stats_reset(void);
/* Runner thread: one exchange (bit i of ok_mask = index i answered) and one
 * pos_solve() duration in microseconds. */
void     uwb_mpoll_note(uint8_t n_polled, uint8_t ok_mask);
void     uwb_mpoll_note_solve(uint32_t us);

/* Raw timestamps of the last completed multi-poll (bench diagnostic, `mp ts`;
 * CONFIG_TAG_MPOLL_TRACE only): the tag's poll TX, and per captured RESP7 the
 * tag's RX plus what the anchor reported. All low 32 bits of the 40-bit DTU
 * clocks. */
#ifdef CONFIG_TAG_MPOLL_TRACE
struct uwb_mpoll_trace {
    uint32_t poll_tx;
    uint8_t  n;
    struct {
        uint16_t src;
        uint32_t rx, poll_rx, resp_tx;
        int32_t  clk_off;
    } e[MPOLL_MAX];
};
void     uwb_mpoll_trace_get(struct uwb_mpoll_trace *out);
#endif

/* ---- Step-timing trace (CONFIG_TAG_MPOLL_TRACE only) ----
 * TRACE_T(tag) stamps k_cycle_get_32() against `tag` (enum mpoll_trace_tag);
 * the deltas between consecutive marks accumulate per step and are read with
 * `mp tr` (reset with `mp trrst`). Without the Kconfig it compiles to nothing.
 * Safe from any context: a spinlock around a few stores. */
#ifdef CONFIG_TAG_MPOLL_TRACE
void uwb_trace_mark(uint8_t tag);
void uwb_trace_get(struct mpoll_trace *out);
void uwb_trace_reset(void);
/* `mp spi`: time one 128-byte SPI read of the CIA diagnostics block and read
 * SPIM1's FREQUENCY register. Returns -errno on a failed transfer. */
int  uwb_trace_spi_probe(uint32_t *us_128b, uint32_t *us_4b, uint32_t *spim_freq_reg);
#define TRACE_T(tag) uwb_trace_mark((uint8_t)(tag))
#else
#define TRACE_T(tag) do { } while (0)
#endif

/* Transmit one TDoA BLINK (0xF0) with the tag's granted short address -- the
 * same address its POS frames use, which is how the gateway resolves a stable
 * Tid from its seat table. Same call contract as position_publish7(): runner
 * thread only, inside its own CFP slot, no uwb_radio_owner claim.
 *
 * tx_at: 0 sends immediately (DWT_START_TX_IMMEDIATE); nonzero arms a
 * delayed TX at that DX_TIME register value (bits [39:8] of the 40-bit
 * device time -- the format dwt_setdelayedtrxtime() takes, and what
 * `(rx_ts40 + offset_ticks) >> 8` produces). See
 * docs/superpowers/plans/2026-08-30-blink-slotted-mac.md Task 1: the caller
 * computes tx_at from the beacon's own RX timestamp so the BLINK's RMARKER
 * lands at a fixed DTU offset from the beacon's, instead of a variable
 * ms-clock delay after software finished processing it. */
/* `moving` is the LIS2HH12's activity verdict (motion_moving in
 * uwb_net_runner.c, set from the interrupt by motion.c). It rides out on
 * BLINK_FLAG_MOVING so the gateway's TDoA filter can apply a zero-velocity
 * update to a stationary tag -- the largest visual improvement available to
 * it, per pos_ekf.h. Passed in rather than read here for the same reason
 * alert_pending is: the runner owns that state, and this file owns the
 * radio. */
void blink_publish(uint16_t src_addr, bool alert_pending, bool moving,
                   uint32_t tx_at);

/* Last position cached by position_publish7(), for the alert frame's last_x/
 * last_y. Returns false (leaving the pointed-to x and y untouched) when there
 * has never been a fix -- the caller sends NaN in that case. */
bool pos_last_get(float *x, float *y);

/* Enqueue a BLE NUS log message (≤19 chars + NUL; drops if queue full). */
void twr_log(const char *fmt, ...);

/* Compatibility shim: called by motion.c; forwards the raw motion state to
 * uwb_net_set_moving() and wakes the runner out of any skip. */
void uwb_set_moving(bool moving);

/* Minimum bytes ever left unused on the SS-TWR thread stack, as a high-water
 * mark. Calibration no longer runs on this thread (see
 * src/cal_run.c and docs/superpowers/specs/2026-08-20-cal-image-rewrite-design.md).
 * After that rewrite, ss_twr_fn() does one-time DW3000 setup and then blocks
 * forever on k_sleep(K_FOREVER) -- it never ranges itself.
 * So this high-water mark covers only that one-time setup path, on a thread
 * that then sleeps forever; it does NOT cover the ranging call
 * chain, which runs on the runner thread in src/uwb_net_runner.c instead.
 * That thread currently has no equivalent `stack`-style diagnostic. Requires
 * CONFIG_INIT_STACKS; returns 0 when unavailable. Read over NUS with `stack`. */
size_t uwb_ss_stack_unused(void);

/* Same, for the BLE sender thread. Only 512 bytes and it calls straight into
 * the BLE host via bt_nus_send() -> bt_gatt_notify(), so it is a candidate for
 * an overflow in its own right. */
size_t uwb_ss_ble_stack_unused(void);

#endif /* UWB_SS_INITIATOR_H_ */
