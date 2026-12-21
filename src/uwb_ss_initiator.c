/*
 * SS-TWR Initiator — Zephyr RTOS adaptation for nRF52833 + DW3000
 *
 * Interrupt-driven (no polling): DW3000 IRQ fires -> callback gives semaphore ->
 * high-priority ranging thread wakes up and processes the event. Computes
 * distance with clock-offset correction and enqueues "D:x.xxm" results in
 * twr_msgq, drained by a dedicated BLE sender thread so the timing-critical
 * path never blocks on BLE TX.
 *
 * PHY (dwt_configure / dwt_configuretxrf / dwt_setlnapamode) was already
 * applied by uwb_init() and persists in the DW3000.
 */

#include "uwb_ss_initiator.h"   /* also pulls in uwb_net_runner.h for uwb_net_set_tier */
#include "mpoll_core.h"
#include "twr_frame.h"
#include "port.h"
#include "deca_device_api.h"
#include "ble_log.h"
#include "phy_config.h"
#include "cal.h"
#include "pos_solver.h"
#include "uwb_radio_owner.h"
#include "uwb_frame_802_15_4z.h"
#include "batt.h"
#include "blink_frame.h"
#include "deca_spi.h"

#include <zephyr/kernel.h>
#ifdef CONFIG_TAG_MPOLL_TRACE
#include <zephyr/logging/log.h>
#endif
#include <string.h>
#include <errno.h>
#include <stdio.h>
#include <stdarg.h>

/* Antenna delay (TX_ANT_DLY / RX_ANT_DLY) comes from phy_config.h — the
 * calibration knob. Edit it there and rebuild to re-calibrate. */

/* ---- Timing (seeded from the working DS initiator for CONFIG_OPTION_07) ----- */
#define UUS_TO_DWT_TIME             65536UL
#define POLL_TX_TO_RESP_RX_DLY_UUS  1000U   /* RX turns on this long after poll TX */
#define RESP_RX_TIMEOUT_UUS         2000U   /* covers full response frame air time */
#define PRE_TIMEOUT                  128U
/* RNG_FAST_MS / RNG_SLOW_MS removed — cadence now owned by uwb_net_runner. */

/* Margin blink_publish() leaves between the end of its k_sleep() and a
 * delayed BLINK's tx_at, for the bounded busy-poll after it to actually
 * catch TXFRS. See blink_publish()'s own comment for the full reasoning. */
#define BLINK_POLL_MARGIN_MS   5U

static uint8_t  frame_seq_nb;

/* ---- BLE result message queue ---------------------------------------------- */
#define TWR_MSG_LEN  20

struct twr_msg {
    char text[TWR_MSG_LEN];
};

/* Unique symbol names: names kept distinct from the example in
 * examples/uwb_ds_initiator.c, which is not currently compiled. */
K_MSGQ_DEFINE(ss_twr_msgq, sizeof(struct twr_msg), 8, 4);

void twr_log(const char *fmt, ...)
{
    struct twr_msg m;
    va_list ap;

    va_start(ap, fmt);
    vsnprintf(m.text, TWR_MSG_LEN, fmt, ap);
    va_end(ap);
    k_msgq_put(&ss_twr_msgq, &m, K_NO_WAIT); /* drop if full */
}

/* ---- BLE sender thread ----------------------------------------------------- */
#define BLE_TX_PRIO   6
#define BLE_TX_STACK  512

K_THREAD_STACK_DEFINE(ss_ble_tx_stack, BLE_TX_STACK);
static struct k_thread ss_ble_tx_tid;

static void ble_tx_fn(void *p1, void *p2, void *p3)
{
    struct twr_msg m;

    ARG_UNUSED(p1); ARG_UNUSED(p2); ARG_UNUSED(p3);
    while (1) {
        if (k_msgq_get(&ss_twr_msgq, &m, K_FOREVER) == 0) {
            ble_log_send(m.text);
        }
    }
}

/* ---- DW3000 IRQ event ------------------------------------------------------ */
/* irq_evt_t is now declared in uwb_ss_initiator.h and shared with the runner. */

static volatile irq_evt_t last_evt;
static K_SEM_DEFINE(irq_sem, 0, 1);

/* ---- Multi-poll capture buffer ----------------------------------------------
 * uwb_mpoll_exchange() captures each RESP7 by POLLING SYS_STATUS from the
 * runner thread (the cal_run.c pattern). An earlier version captured them in
 * the GPIO ISR callbacks; SPI from the ISR times out (RTT, 2026-12-18), so
 * that path was removed. The ISR callbacks below are the plain wait_event()
 * ones again. */
#define MP_CAP_LEN     24u   /* longest frame captured, excl. FCS (RESP7 is 20) */

struct mp_capture {
    uint32_t rx_ts_lo32;
    int32_t  clk_off;
    uint8_t  len;                 /* excl. FCS */
    uint8_t  data[MP_CAP_LEN];
};

static struct mp_capture   mp_cap[MPOLL_MAX];
static volatile uint32_t   last_rx_status;

uint32_t uwb_last_rx_status(void)
{
    return last_rx_status;
}

static void cb_txdone(const dwt_cb_data_t *d)
{
    ARG_UNUSED(d);
    last_evt = EVT_TXFRS;
    k_sem_give(&irq_sem);
}

static void cb_rxok(const dwt_cb_data_t *d)
{
    last_rx_status = d->status;
    last_evt = EVT_RXFCG;
    k_sem_give(&irq_sem);
}

static void cb_rxto(const dwt_cb_data_t *d)
{
    ARG_UNUSED(d);
    last_evt = EVT_RXTO;
    k_sem_give(&irq_sem);
}

static void cb_rxerr(const dwt_cb_data_t *d)
{
    ARG_UNUSED(d);
    last_evt = EVT_RXERR;
    k_sem_give(&irq_sem);
}

/*
 * Enable DW3000 IRQ, wait for an event, then disable IRQ.
 * Returns EVT_RXTO when the kernel timeout expires (no event received).
 * IRQ is always DISABLED on return so the caller can safely do SPI work.
 *
 * dwt_isr() is dispatched from the GPIO ISR (via process_deca_irq), where it
 * both decodes the event into last_evt and gives irq_sem -- so k_sem_take()
 * returning means the event is already decoded.
 *
 * DO NOT RESTRUCTURE THIS WITHOUT HARDWARE EVIDENCE. Two rewrites were tried
 * while chasing a calibration crash and both had to be reverted, each dropping
 * accepted ranges to 1 in 100 (`CALp 100 1`, zero size/header rejects, i.e. 99
 * pure RX timeouts):
 *
 *   1. Deferring dwt_isr() into this thread via an ISR notifier + semaphore.
 *   2. Draining with the IRQ masked *before* arming it, and returning early
 *      when that drain produced an event.
 *
 * Both look more correct than what is here -- (2) genuinely closes a window
 * where this thread runs SPI with the interrupt armed -- but the receive path
 * depends on the order below in ways that are not captured by reading it. The
 * crash that motivated the rewrites was an array overrun in
 * run_calibration_locked(), not anything in this function.
 */
irq_evt_t wait_event(k_timeout_t timeout)
{
    k_sem_reset(&irq_sem);
    last_evt = EVT_NONE;

    port_EnableEXT_IRQ();

    /* Handle an edge that fired while IRQ was disabled. */
    if (port_CheckEXT_IRQ()) {
        process_deca_irq();
    }

    if (k_sem_take(&irq_sem, timeout) != 0) {
        port_DisableEXT_IRQ();
        return EVT_RXTO;
    }

    port_DisableEXT_IRQ();
    return last_evt;
}

/* ---- SS-TWR ranging thread ------------------------------------------------- */
#define SS_TWR_PRIO   2
/* 4096, not 2048: the calibration path is by far the deepest in this firmware.
 * cal_filtered_mean() alone declares two int32_t[CAL_MAX_SAMPLES] arrays --
 * 1 KB of locals in a single frame -- on top of run_calibration_locked(),
 * run_calibration(), the double-precision ToF math, and vsnprintf() in
 * twr_log(). At 2048 that ran with little margin, and the failure mode is an
 * MPU fault (CONFIG_HW_STACK_PROTECTION=y) which, with no console, is a silent
 * reset: exactly "the tag disconnects and never says whether cal worked".
 * The extra 2 KB is nothing against 128 KB of RAM. */
#define SS_TWR_STACK  4096

K_THREAD_STACK_DEFINE(ss_twr_stack, SS_TWR_STACK);
static struct k_thread ss_twr_tid;

#define INT_RX_PHASE  (DWT_INT_RXFCG_BIT_MASK | DWT_INT_RXFTO_BIT_MASK | \
                       DWT_INT_RXPTO_BIT_MASK  | SYS_STATUS_ALL_RX_ERR)

/* Timing of the poll, in UUS, used to place the RX-on instant (see
 * uwb_mpoll_exchange()). Response preamble+SFD (SHR) at PLEN_256 is 268.654 us
 * = 262 uus; a frame byte costs ~9.4 us at 850 kbps, rounded up to 10 uus;
 * PHR ~22 us. */
#define MPOLL_RESP_SHR_UUS    262U
#define MPOLL_PHR_UUS          22U
#define MPOLL_BYTE_UUS         10U
#define MPOLL_RX_MARGIN_UUS   250U   /* RX is on this long before the first preamble (100 lost ~half of index 0 on the bench) */
#define MPOLL_TAIL_UUS        700U   /* window kept open after the last response is due */
#define MPOLL_CLEAR_MASK  (DWT_INT_TXFRS_BIT_MASK | SYS_STATUS_ALL_RX_GOOD | \
                           SYS_STATUS_ALL_RX_TO | SYS_STATUS_ALL_RX_ERR)

#ifdef CONFIG_TAG_MPOLL_TRACE
LOG_MODULE_REGISTER(mpoll, LOG_LEVEL_INF);

extern volatile uint32_t deca_spi_read_errs;   /* platform/deca_spi.c */

/* Raw timestamps of the last completed exchange, for `mp ts` (bench diagnostic). */
static struct uwb_mpoll_trace mp_trace;
static struct k_spinlock      mp_trace_lock;

void uwb_mpoll_trace_get(struct uwb_mpoll_trace *out)
{
    k_spinlock_key_t key = k_spin_lock(&mp_trace_lock);

    *out = mp_trace;
    k_spin_unlock(&mp_trace_lock, key);
}
#endif

/* RX level of the frame just received (dB x10), read with two register reads
 * instead of dwt_readdiagnostics(): that call pulls the whole CIA block (two
 * 108-byte bursts with DW_CIA_DIAG_LOG_ALL, ~216 B of SPI, the dominant cost
 * between "RX received" and "RX re-armed" on the ABCN path) to use two fields
 * of it. SPI transactions here, each a 2-byte header plus the data:
 *   IP_DIAG_1  (0xC002C) 4 B  -> ipatovPower     = bits [16:0]
 *   IP_DIAG_12 (0xC0058) 2 B  -> ipatovAccumCount = bits [11:0]
 * The level is the same number as the full read (mpoll_level_from_cia(),
 * tests/mpoll_core). Same preconditions as dwt_readdiagnostics(): call it
 * right after the frame, before any further RX is armed, with CIADONE seen
 * (the caller checks) and the DW3000 IRQ masked (wait_event() returned). Not
 * for ISR context. Returns 0, or -EIO on a failed SPI read / -EINVAL when the
 * CIA gave zero power or count. */
int uwb_read_level_min(int16_t *level_dbm10)
{
    uint8_t h1[2], h12[2], b1[4], b12[2];

    if (level_dbm10 == NULL || mpoll_dw_read_header(MPOLL_REG_IP_DIAG_1, h1) < 0 ||
        mpoll_dw_read_header(MPOLL_REG_IP_DIAG_12, h12) < 0) {
        return -EINVAL;
    }
    if (readfromspi(2, h1, sizeof(b1), b1) != 0 ||
        readfromspi(2, h12, sizeof(b12), b12) != 0) {
        return -EIO;
    }
    uint32_t p1  = (uint32_t)b1[0] | ((uint32_t)b1[1] << 8) |
                   ((uint32_t)b1[2] << 16) | ((uint32_t)b1[3] << 24);
    uint32_t p12 = (uint32_t)b12[0] | ((uint32_t)b12[1] << 8);

    return mpoll_level_from_cia(p1, p12, level_dbm10);
}

#ifdef CONFIG_TAG_MPOLL_TRACE
/* ---- Step-timing trace (T1 of the TWR hardening plan) ---- */
#include <nrfx.h>   /* pulls in the MDK (NRF_SPIM_Type); <nrf.h> is not on the NCS 3.2.4 include path */

#include <cmsis_core.h>   /* DWT->CYCCNT */

static struct mpoll_trace tr_state;
static struct k_spinlock  tr_lock;
static bool                tr_ready;

/* k_cycle_get_32() is the 32768 Hz RTC on this part (30.5 us per tick, and
 * sys_clock_hw_cycles_per_sec() / 1e6 == 0): useless for steps of tens of
 * microseconds. The trace uses the Cortex-M4 DWT cycle counter instead
 * (64 MHz core clock, wraps every ~67 s, the core subtracts unsigned). */
#define TR_CYC_PER_US (SystemCoreClock / 1000000u)

static inline uint32_t tr_cycles(void)
{
    return DWT->CYCCNT;
}

static void tr_init_locked(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    mpoll_trace_init(&tr_state, TR_CYC_PER_US);
    tr_ready = true;
}

void uwb_trace_mark(uint8_t tag)
{
    k_spinlock_key_t key = k_spin_lock(&tr_lock);

    if (!tr_ready) {
        tr_init_locked();
    }
    uint32_t cyc = tr_cycles();   /* after the lock: the counter is enabled by then */
    mpoll_trace_mark(&tr_state, tag, cyc);
    k_spin_unlock(&tr_lock, key);
}

void uwb_trace_get(struct mpoll_trace *out)
{
    k_spinlock_key_t key = k_spin_lock(&tr_lock);

    if (!tr_ready) {
        tr_init_locked();
    }
    *out = tr_state;
    k_spin_unlock(&tr_lock, key);
}

void uwb_trace_reset(void)
{
    k_spinlock_key_t key = k_spin_lock(&tr_lock);

    if (tr_ready) {
        mpoll_trace_reset(&tr_state);
    }
    k_spin_unlock(&tr_lock, key);
}

/* 0xC0000 is the first CIA diagnostics register (IP_TOA_LO): header 0x58 0x00
 * is "read, extended address, file 0x0C, offset 0". 128 bytes of it cost the
 * same as the 108-byte bursts dwt_readdiagnostics() issues. */
int uwb_trace_spi_probe(uint32_t *us_128b, uint32_t *us_4b, uint32_t *spim_freq_reg)
{
    static uint8_t buf[128];
    uint8_t hdr[2] = { 0x58u, 0x00u };
    k_spinlock_key_t key = k_spin_lock(&tr_lock);

    if (!tr_ready) {
        tr_init_locked();
    }
    k_spin_unlock(&tr_lock, key);

    /* A 4-byte read is almost all per-transaction overhead (mutex, driver,
     * CS); 128 B minus 4 B is the bus rate. */
    uint32_t t0 = tr_cycles();
    int ret = readfromspi(2, hdr, sizeof(buf), buf);
    uint32_t t1 = tr_cycles();
    int ret4 = readfromspi(2, hdr, 4, buf);
    uint32_t t2 = tr_cycles();

    *us_128b = (t1 - t0) / TR_CYC_PER_US;
    *us_4b   = (t2 - t1) / TR_CYC_PER_US;
    *spim_freq_reg = ((NRF_SPIM_Type *)DT_REG_ADDR(DT_NODELABEL(spi1)))->FREQUENCY;
    return ret != 0 ? ret : ret4;
}
#endif /* CONFIG_TAG_MPOLL_TRACE */

static void mp_note_e0(uint8_t seen, bool idx0_ok);   /* defined with the statistics below */

/* What the receiver saw, as MPOLL_E0_* bits, from one SYS_STATUS read. */
static uint8_t mp_err_bits(uint32_t st)
{
    uint8_t b = 0;

    if (st & DWT_INT_RXPHE_BIT_MASK) {
        b |= MPOLL_E0_PHE;
    }
    if (st & (DWT_INT_RXFCE_BIT_MASK | DWT_INT_RXFSL_BIT_MASK)) {
        b |= MPOLL_E0_FCE;
    }
    if (st & DWT_INT_RXSTO_BIT_MASK) {
        b |= MPOLL_E0_SFDTO;
    }
    if (st & ((SYS_STATUS_ALL_RX_ERR | SYS_STATUS_ALL_RX_TO) &
              ~(DWT_INT_RXPHE_BIT_MASK | DWT_INT_RXFCE_BIT_MASK |
                DWT_INT_RXFSL_BIT_MASK | DWT_INT_RXSTO_BIT_MASK))) {
        b |= MPOLL_E0_OTHER;
    }
    return b;
}

int uwb_mpoll_exchange(uint16_t my_addr, const uint16_t *addr, uint8_t n,
                       uint16_t gap_us, struct mpoll_resp out[])
{
    if (addr == NULL || out == NULL || n == 0 || n > MPOLL_MAX) {
        return -EINVAL;
    }
    for (uint8_t i = 0; i < n; i++) {
        out[i].ok      = false;
        out[i].range_m = 0.0f;
    }
    if (gap_us < MPOLL_GAP_US_MIN) {
        gap_us = MPOLL_GAP_US_MIN;
    } else if (gap_us > MPOLL_GAP_US_MAX) {
        gap_us = MPOLL_GAP_US_MAX;
    }

    uint16_t delays[MPOLL_MAX];
    struct uwb_anchor_slot slots[MPOLL_MAX];

    uint16_t base_uus = uwb_mpoll_base_get();
    uint32_t rxm_uus  = uwb_mpoll_rxm_get();

    mpoll_delays_base(base_uus, gap_us, n, delays);
    for (uint8_t i = 0; i < n; i++) {
        slots[i].addr     = addr[i];
        slots[i].delay_us = delays[i];   /* interpreted in uus (spec) */
    }

    uint8_t poll[UWB_FRAME_LEN_MPOL(MPOLL_MAX)];
    int plen = uwb_frame_multipoll_build(poll, sizeof(poll), my_addr, slots, n, 0u);

    if (plen < 0) {
        return plen;
    }
    uwb_frame_set_seq_num(poll, frame_seq_nb++);

    /* RX must be ON before the first response's preamble starts, measured
     * from the poll's RMARKER: the response preamble begins
     * BASE - SHR after it, and the poll's own tail (PHR + payload + FCS)
     * still has to go out. dwt_setrxaftertxdelay() counts from the END of the
     * poll, so: BASE - SHR - tail - margin. For n = 4 (31 B + FCS) that is
     * 1000 - 262 - 352 - 250 = 136 uus. (The tail estimate ignores the
     * Reed-Solomon parity: the real tail is ~27 uus longer, so RX is really on
     * ~277 uus early, not 250.) base and margin are the `mp base` / `mp rxm`
     * knobs. */
    uint32_t poll_tail_uus = (uint32_t)(plen + FCS_LEN) * MPOLL_BYTE_UUS + MPOLL_PHR_UUS;
    int32_t  rx_delay_s    = mpoll_rx_delay_uus(base_uus, MPOLL_RESP_SHR_UUS,
                                                poll_tail_uus, rxm_uus);
    uint32_t rx_delay_uus  = rx_delay_s > 0 ? (uint32_t)rx_delay_s : 1u;

    /* Window: until the last response is due plus a tail, measured from the
     * poll TX; the poll itself is ~0.4 ms. 1 uus = 1.0256 us. */
    uint32_t win_ms = ((uint32_t)delays[n - 1] + MPOLL_TAIL_UUS + 400U) * 1026U / 1000000U + 3U;

    dwt_forcetrxoff();
    dwt_writesysstatuslo(MPOLL_CLEAR_MASK);
    dwt_setrxtimeout(0);
    dwt_setpreambledetecttimeout(0);
    dwt_setrxaftertxdelay(rx_delay_uus);
    dwt_writetxdata((uint16_t)plen, poll, 0);
    dwt_writetxfctrl((uint16_t)(plen + FCS_LEN), 0, 1);

    /* POLLED, not interrupt-driven: the DW3000 line stays masked and this
     * thread reads SYS_STATUS itself, the cal_run.c pattern. The first version
     * captured each RESP7 inside the GPIO ISR, and SPI reads from the ISR time
     * out (RTT, 2026-12-18: "spi_nrfx_spim: Timeout waiting for transfer
     * complete" on every exchange): the timeout blocked the ISR through the
     * next responses and left stale bytes in the ones it did read. */
    port_DisableEXT_IRQ();

    bool    tx_done = false;
    uint8_t ncap    = 0;
    int ret;

    if (dwt_starttx(DWT_START_TX_IMMEDIATE | DWT_RESPONSE_EXPECTED) != DWT_SUCCESS) {
        ret = -EIO;
        goto restore;
    }

    int64_t t_end = k_uptime_get() + win_ms;
    uint8_t k = 0;
    uint8_t seen0 = 0;   /* MPOLL_E0_* bits seen before the first matching response */

    while (k < n && k_uptime_get() < t_end) {
        uint32_t st = dwt_readsysstatuslo();

        if (st & DWT_INT_TXFRS_BIT_MASK) {
            tx_done = true;
            dwt_writesysstatuslo(DWT_INT_TXFRS_BIT_MASK);
        }
        if (st & DWT_INT_RXFCG_BIT_MASK) {
            TRACE_T(MPT_MP_RX_DET);
            uint16_t flen = dwt_getframelength();   /* includes the FCS */
            bool     good = flen >= (uint16_t)(TWR_RESP_LEN + FCS_LEN) &&
                            flen <= (uint16_t)(MP_CAP_LEN + FCS_LEN);
            struct mp_capture *c = &mp_cap[k];
            uint8_t len = good ? (uint8_t)(flen - FCS_LEN) : 0u;

            /* Timestamp, clock offset and data before the re-arm. SPI
             * transactions between "frame detected" and "re-armed", in order
             * (measure with `mp tr` on an rtt.conf build, T1): SYS_STATUS
             * read (loop head), frame length, RX timestamp, clock offset (the
             * carrier integrator restarts with the next RX), frame data,
             * SYS_STATUS clear, RX enable. No CIA diagnostics are read on
             * this path at all; none can be dropped without corrupting the
             * range (clock offset and data MUST precede the re-arm). */
            if (good) {
                c->rx_ts_lo32 = dwt_readrxtimestamplo32();
                TRACE_T(MPT_MP_RD_TS);          /* includes dwt_getframelength() */
                c->clk_off    = (int32_t)dwt_readclockoffset();
                TRACE_T(MPT_MP_RD_DIAG);        /* this path's "diagnostic" is the clock offset */
                /* Poison first: a SPI read that fails must not leave the
                 * previous frame's bytes to parse as this one (0xA5 is no
                 * frame type, so the 0xF4 check below rejects it). */
                memset(c->data, 0xA5, sizeof(c->data));
                dwt_readrxdata(c->data, len, 0);
                TRACE_T(MPT_MP_RD_DATA);
            }
            dwt_writesysstatuslo(SYS_STATUS_ALL_RX_GOOD);
            (void)dwt_rxenable(DWT_START_RX_IMMEDIATE);
            TRACE_T(MPT_MP_REARM);
            /* Byte compares only: type 0xF4 at [9], dest (LE) at [5..6]. A
             * foreign frame must not use up a capture slot. */
            if (good && c->data[9] == TWR_FRAME_TYPE_RESP &&
                c->data[5] == (uint8_t)(my_addr & 0xFFu) &&
                c->data[6] == (uint8_t)(my_addr >> 8)) {
                c->len = len;
                k++;
            } else if (k == 0u) {
                seen0 |= MPOLL_E0_FOREIGN;
            }
        } else if (st & (SYS_STATUS_ALL_RX_ERR | SYS_STATUS_ALL_RX_TO)) {
            if (k == 0u) {
                seen0 |= mp_err_bits(st);
            }
            dwt_writesysstatuslo(SYS_STATUS_ALL_RX_ERR | SYS_STATUS_ALL_RX_TO);
            (void)dwt_rxenable(DWT_START_RX_IMMEDIATE);
        }
    }
    ncap = k;
    dwt_forcetrxoff();
    if (dwt_readsysstatuslo() & DWT_INT_TXFRS_BIT_MASK) {
        tx_done = true;
    }
    dwt_writesysstatuslo(MPOLL_CLEAR_MASK);

    if (!tx_done) {
        ret = -EIO;
        goto restore;
    }

    uint32_t poll_tx_ts = dwt_readtxtimestamplo32();
    int      answered   = 0;
#ifdef CONFIG_TAG_MPOLL_TRACE
    struct uwb_mpoll_trace tr = { .poll_tx = poll_tx_ts };
#endif

    for (uint8_t c = 0; c < ncap && c < MPOLL_MAX; c++) {
        const struct mp_capture *cap = &mp_cap[c];
        uint16_t src, dest, quality;
        uint32_t poll_rx_lo32, resp_tx_lo32;

        if (twr_resp_parse(cap->data, cap->len, &src, &dest, &poll_rx_lo32,
                           &resp_tx_lo32, &quality) != 0 || dest != my_addr) {
            continue;
        }
#ifdef CONFIG_TAG_MPOLL_TRACE
        if (tr.n < MPOLL_MAX) {
            tr.e[tr.n].src     = src;
            tr.e[tr.n].rx      = cap->rx_ts_lo32;
            tr.e[tr.n].poll_rx = poll_rx_lo32;
            tr.e[tr.n].resp_tx = resp_tx_lo32;
            tr.e[tr.n].clk_off = cap->clk_off;
            tr.n++;
        }
#endif
        for (uint8_t i = 0; i < n; i++) {
            if (addr[i] == src && !out[i].ok) {
                out[i].range_m = mpoll_range_m(poll_tx_ts, cap->rx_ts_lo32,
                                               poll_rx_lo32, resp_tx_lo32,
                                               cap->clk_off);
                out[i].ok = true;
                answered++;
                break;
            }
        }
    }
    ret = answered;
    mp_note_e0(seen0, out[0].ok);
#ifdef CONFIG_TAG_MPOLL_TRACE
    /* RTT diagnostic (rtt.conf build only): one line per exchange, then one
     * per captured frame with its raw bytes and the range it gave. */
    LOG_INF("MP n=%u gap=%u ncap=%u ans=%d tx=%08x spierr=%u", n, gap_us, ncap,
            answered, poll_tx_ts, deca_spi_read_errs);
    for (uint8_t c = 0; c < ncap && c < MPOLL_MAX; c++) {
        const struct mp_capture *cap = &mp_cap[c];
        const uint8_t *b = cap->data;

        LOG_INF(" c%u len=%u rx=%08x coff=%d", c, cap->len, cap->rx_ts_lo32, cap->clk_off);
        LOG_HEXDUMP_INF(b, cap->len, " data");
    }
    for (uint8_t i = 0; i < n; i++) {
        LOG_INF(" i%u a=%04x ok=%d mm=%d", i, addr[i], out[i].ok,
                out[i].ok ? (int)(out[i].range_m * 1000.0f) : -1);
    }
    {
        k_spinlock_key_t key = k_spin_lock(&mp_trace_lock);

        mp_trace = tr;
        k_spin_unlock(&mp_trace_lock, key);
    }
#endif

restore:
    /* uwb_radio_owner PHY-state contract: leave the timing registers as the
     * rest of the runner expects them. */
    dwt_setrxaftertxdelay(POLL_TX_TO_RESP_RX_DLY_UUS);
    dwt_setrxtimeout(RESP_RX_TIMEOUT_UUS);
    dwt_setpreambledetecttimeout(PRE_TIMEOUT);
    /* TXFRS out of the mask again (see wait_event() users that poll it). */
    dwt_setinterrupt(INT_RX_PHASE, 0, DWT_ENABLE_INT_ONLY);
    return ret;
}

/* Format a metre value as a signed "x.xx" string (centimetre resolution),
 * without relying on %f. */
static void fmt_coord(char *buf, size_t len, float v)
{
    /* Reject NaN/Inf/out-of-range (untrusted radio data) before the int cast,
     * which would otherwise be undefined behaviour. The negated range test is
     * also false for NaN, so NaN is caught too. The +/-9999.99 m bound also
     * caps each coordinate at 7 chars so "P:x.xx,y.yy\n" always fits TWR_MSG_LEN. */
    if (!(v > -10000.0f && v < 10000.0f)) {
        v = 0.0f;
    }

    int cm = (int)(v * 100.0f);     /* truncates toward zero */
    const char *sign = (cm < 0) ? "-" : "";

    if (cm < 0) {
        cm = -cm;
    }
    snprintf(buf, len, "%s%d.%02d", sign, cm / 100, cm % 100);
}

/*
 * Single output seam for a solved position. Today: format "P:x.xx,y.yy\n"
 * (<=20 bytes for the NUS limit) and enqueue to the BLE sender. A future
 * UWB-to-master sender replaces only this function body.
 */
static float    last_pos_x, last_pos_y;
static volatile bool last_pos_valid;

bool pos_last_get(float *x, float *y)
{
    if (!last_pos_valid) {
        return false;
    }
    *x = last_pos_x;
    *y = last_pos_y;
    return true;
}

/* ---- Multi-poll statistics and runtime knobs --------------------------- */
static struct mpoll_stats mp_stats;
static struct k_spinlock  mp_lock;
static volatile uint16_t  mp_gap_us = MPOLL_GAP_US_DEFAULT;
static volatile uint16_t  mp_base_uus = MPOLL_BASE_UUS;
static volatile bool      mp_raw;
static uint16_t           pos7_fix_cnt;

bool uwb_mpoll_raw_get(void) { return mp_raw; }
void uwb_mpoll_raw_set(bool on) { mp_raw = on; }
uint16_t uwb_mpoll_gap_get(void) { return mp_gap_us; }

int uwb_mpoll_gap_set(uint16_t us)
{
    if (us < MPOLL_GAP_US_MIN || us > MPOLL_GAP_US_MAX) {
        return -ERANGE;
    }
    if (!mpoll_delays_fit(mp_base_uus, us, MPOLL_MAX)) {
        return -E2BIG;   /* the last response would pass the anchors' 5000 uus */
    }
    mp_gap_us = us;
    return 0;
}

static volatile uint16_t mp_rxm_uus  = MPOLL_RX_MARGIN_UUS;

uint16_t uwb_mpoll_base_get(void) { return mp_base_uus; }
uint16_t uwb_mpoll_rxm_get(void) { return mp_rxm_uus; }

int uwb_mpoll_base_set(uint16_t uus)
{
    if (!mpoll_base_ok(uus)) {
        return -ERANGE;
    }
    if (!mpoll_delays_fit(uus, mp_gap_us, MPOLL_MAX)) {
        return -E2BIG;   /* the last response would pass the anchors' 5000 uus */
    }
    mp_base_uus = uus;
    return 0;
}

int uwb_mpoll_rxm_set(uint16_t uus)
{
    if (!mpoll_rxm_ok(uus)) {
        return -ERANGE;
    }
    mp_rxm_uus = uus;
    return 0;
}

static void mp_note_e0(uint8_t seen, bool idx0_ok)
{
    k_spinlock_key_t k = k_spin_lock(&mp_lock);

    mpoll_stats_e0(&mp_stats, seen, idx0_ok);
    k_spin_unlock(&mp_lock, k);
}

const struct mpoll_stats *uwb_mpoll_stats(void) { return &mp_stats; }

void uwb_mpoll_stats_get(struct mpoll_stats *out)
{
    k_spinlock_key_t k = k_spin_lock(&mp_lock);

    *out = mp_stats;
    k_spin_unlock(&mp_lock, k);
}

void uwb_mpoll_stats_reset(void)
{
    k_spinlock_key_t k = k_spin_lock(&mp_lock);

    mpoll_stats_reset(&mp_stats);
    k_spin_unlock(&mp_lock, k);
}

void uwb_mpoll_note(uint8_t n_polled, uint8_t ok_mask)
{
    k_spinlock_key_t k = k_spin_lock(&mp_lock);

    mpoll_stats_note(&mp_stats, n_polled, ok_mask);
    k_spin_unlock(&mp_lock, k);
}

void uwb_mpoll_note_solve(uint32_t us)
{
    k_spinlock_key_t k = k_spin_lock(&mp_lock);

    mpoll_stats_solve(&mp_stats, us);
    k_spin_unlock(&mp_lock, k);
}

/* Metres -> signed millimetres, rounded half away from zero; NaN/huge -> 0. */
static int32_t m_to_mm(float v)
{
    if (!(v > -2000000.0f && v < 2000000.0f)) {
        return 0;
    }
    v *= 1000.0f;
    return (int32_t)(v < 0.0f ? v - 0.5f : v + 0.5f);
}

void position_publish7(const struct pos_result *pos, const uint16_t used[MPOLL_MAX],
                       const uint16_t range_mm[MPOLL_MAX], uint8_t n_used,
                       uint16_t src_addr, uint8_t flags, const struct uwb_dl *dl)
{
    struct twr_pos p;
    uint16_t dest;

    if (used == NULL || dl == NULL || n_used == 0 || n_used > MPOLL_MAX ||
        (pos == NULL && range_mm == NULL)) {
        return;
    }

    memset(&p, 0, sizeof(p));
    p.fix_cnt  = pos7_fix_cnt++;
    p.batt     = batt_soc_cached();
    /* INFO passes (ruling B1): the reporter then forwards a TAGINFO. */
    p.flags    = flags & (TWR_POS_F_MOVING | TWR_POS_F_ALERT | TWR_POS_F_INFO);
    p.moving_p = (uint16_t)(dl->moving_sf * 2u);   /* 100 ms units */
    p.static_p = (uint16_t)(dl->static_sf * 2u);
    p.act_seq  = dl->act_seq;
    for (int i = 0; i < 4; i++) {
        p.anchors[i] = (i < n_used) ? used[i] : 0xFFFFu;
    }

    if (pos != NULL) {
        char xs[16], ys[16];
        float res_mm = pos->residual_m * 1000.0f;

        last_pos_x     = pos->x;
        last_pos_y     = pos->y;
        last_pos_valid = true;

        p.u.fix.x_mm   = m_to_mm(pos->x);
        p.u.fix.y_mm   = m_to_mm(pos->y);
        p.u.fix.res_mm = (res_mm > 0.0f && res_mm < 65535.0f)
                       ? (uint16_t)(res_mm + 0.5f) : (res_mm >= 65535.0f ? 65535u : 0u);
        dest = used[0];

        /* The BLE console line stays alongside the UWB frame: the only
         * independent check that the tag solved what the gateway received. */
        fmt_coord(xs, sizeof(xs), pos->x);
        fmt_coord(ys, sizeof(ys), pos->y);
        twr_log("P:%s,%s\n", xs, ys);
    } else {
        p.flags |= TWR_POS_F_RAW;
        dest = used[0];
        for (int i = 0; i < 4; i++) {
            p.u.raw.range_mm[i] = (i < n_used) ? range_mm[i] : MPOLL_RANGE_NONE;
        }
        for (int i = 0; i < n_used; i++) {
            if (range_mm[i] != MPOLL_RANGE_NONE) {
                dest = used[i];   /* first anchor that answered */
                break;
            }
        }
        twr_log("P:RAW\n");
    }

    uint8_t buf[TWR_POS_LEN];
    int len = twr_pos_build(buf, sizeof(buf), src_addr, dest, &p);

    if (len < 0) {
        return;
    }

    /* Force IDLE before this TX: the multi-poll exchange can end with the PHY
     * in an unknown state, and an immediate-TX command is not honoured from
     * non-IDLE. Nothing has been transmitted or received since, so there is no
     * new abort here for dwt_writesysstatuslo() to clear. */
    dwt_forcetrxoff();

    uwb_frame_set_seq_num(buf, frame_seq_nb++);

    dwt_writetxdata((uint16_t)len, buf, 0);
    dwt_writetxfctrl((uint16_t)(len + FCS_LEN), 0, 0);

    if (dwt_starttx(DWT_START_TX_IMMEDIATE) != DWT_SUCCESS) {
        dwt_forcetrxoff();
        dwt_writesysstatuslo(SYS_STATUS_ALL_RX_TO | SYS_STATUS_ALL_RX_ERR);
        return;
    }

    /* Bounded poll for TXFRS rather than wait_event(): that helper opens with
     * k_sem_reset() and closes with a global port_DisableEXT_IRQ(), which is
     * destructive to the runner's own RX arming (see src/uwb_radio_owner.h).
     * The frame is ~1.3 ms of airtime; 30 iterations at 100 us each is ~3 ms,
     * leaving headroom against the T_SLOT_MS=8 multi-poll slot. */
    for (int i = 0; i < 30; i++) {
        if (dwt_readsysstatuslo() & DWT_INT_TXFRS_BIT_MASK) {
            dwt_writesysstatuslo(DWT_INT_TXFRS_BIT_MASK);
            return;
        }
        k_busy_wait(100);
    }
    dwt_forcetrxoff();
    dwt_writesysstatuslo(SYS_STATUS_ALL_RX_TO | SYS_STATUS_ALL_RX_ERR);
}

/*
 * Transmit one TDoA BLINK (0xF0). Same transmit sequence as
 * position_publish7() above -- deliberately, so the two share the forced-IDLE
 * entry, the shared frame_seq_nb, and the bounded TXFRS poll rather than
 * growing a second, subtly different TX path. Call from the runner thread
 * only, inside its own CFP slot: no uwb_radio_owner claim, exactly like
 * position_publish7().
 *
 * blink_seq is a plain per-tag counter that wraps at 256. The gateway's
 * collector keys groups on (tag_addr, blink_seq) with a 150 ms window, far
 * shorter than the ~51 s a value takes to recur at 5 Hz, so no extra
 * disambiguator is needed -- see the anchor repo's src/tdoa_collect.c.
 *
 * tx_at != 0 is this firmware's FIRST-EVER use of DWT_START_TX_DELAYED --
 * every other TX in this tree (this function included, until Task 1 of
 * docs/superpowers/plans/2026-08-30-blink-slotted-mac.md) is
 * DWT_START_TX_IMMEDIATE. Treated as a genuine hardware risk, not a
 * mechanical copy of the ANCLA side's delayed-TX sites: see CLAUDE.md
 * (ANCLA) on "A delayed TX's arm deadline is DX_TIME - SHR, not DX_TIME" and
 * "A delayed TX armed immediately after another TX fails dwt_starttx()
 * deterministically" -- both cost that project two bench cycles the first
 * time this exact class of call was written. The dwt_forcetrxoff() just
 * below is this port's dose of the second lesson, applied conservatively
 * (the preceding operation here is always an RX, the beacon, which per that
 * same entry should already leave the TSE idle on its own -- but this port
 * has never exercised delayed TX at all, so the ANCLA precedent is not
 * assumed to transfer without a bench check, which is Task 1's own
 * checklist item, not this comment's job to perform).
 */
static uint8_t blink_seq_nb;

void blink_publish(uint16_t src_addr, bool alert_pending, bool moving,
                   uint32_t tx_at)
{
    struct blink_frame bf = {
        .src_addr = src_addr,
        .seq      = blink_seq_nb++,
        /* The same source and the same "no reading" sentinel the 0xEA POS
         * frame uses (UWB_FRAME_POS_SOC_CONNECTED, 0xFF) -- batt_soc_cached()
         * already returns it when the charger has no valid reading. */
        .batt_soc = batt_soc_cached(),
        /* Both flags in one byte. BLINK_FLAG_MOVING is proto 5: a proto-4
         * receiver rejects the frame outright on the reserved-bit check
         * rather than misreading it, which is what that check is for. */
        .flags    = (uint8_t)((alert_pending ? BLINK_FLAG_ALERT : 0u) |
                              (moving ? BLINK_FLAG_MOVING : 0u)),
    };

    uint8_t buf[BLINK_FRAME_LEN];
    int len = blink_frame_build(buf, sizeof(buf), src_addr, frame_seq_nb++, &bf);

    if (len < 0) {
        return;
    }

    /* Force IDLE before this TX, for the reason position_publish7() states:
     * an immediate-TX command is not honoured from a non-IDLE PHY. Also the
     * pre-arm step a delayed TX needs -- see the function comment above. */
    dwt_forcetrxoff();

    dwt_writetxdata((uint16_t)len, buf, 0);
    dwt_writetxfctrl((uint16_t)(len + FCS_LEN), 0, 0);

    int mode = DWT_START_TX_IMMEDIATE;

    if (tx_at != 0) {
        dwt_setdelayedtrxtime(tx_at);
        mode = DWT_START_TX_DELAYED;
    }

    if (dwt_starttx(mode) != DWT_SUCCESS) {
        dwt_forcetrxoff();
        dwt_writesysstatuslo(SYS_STATUS_ALL_RX_TO | SYS_STATUS_ALL_RX_ERR);
        return;
    }

    /* The fixed 30 * 100 us = 3 ms bound below is sized for an IMMEDIATE
     * TX's own airtime (~1.3 ms) -- position_publish7()'s comment on the same
     * shape explains why a bounded poll is used at all instead of
     * wait_event(). A delayed BLINK can legitimately not fire for most of a
     * superframe (up to ~146 ms at the last slot, per
     * docs/superpowers/plans/2026-08-30-blink-slotted-mac.md's slot
     * arithmetic): polling only 3 ms would force-abort a transmission the
     * hardware has correctly armed and is simply waiting to send, on every
     * tag whose slot is not the very first. So the bulk of a genuine delay
     * is slept (k_sleep, not busy-wait -- this thread has nothing else to do
     * until its own frame goes out), and only the last few ms are polled the
     * same way an immediate TX already is.
     *
     * dwt_readsystimestamphi32() and tx_at share the same units -- both are
     * bits [39:8] of the 40-bit device time, ~4.006 ns per tick (CLAUDE.md,
     * ANCLA, "dwt_readsystimestamphi32() wraps every ~17.2 s"). The signed
     * difference is correct across that ~17.2 s wrap for any genuinely
     * future tx_at, which one superframe (200 ms) always is. */
    if (tx_at != 0) {
        int32_t  ticks_left = (int32_t)(tx_at - dwt_readsystimestamphi32());
        uint32_t sleep_ms   = 0;

        if (ticks_left > 0) {
            /* ticks_left * 4006 is picoseconds (4.006 ns/tick = 4006
             * ps/tick); ps -> ms needs /1e9, not /1e6. Fixed 2026-09-01: the
             * /1e6 version computed microseconds and mislabelled them
             * milliseconds -- a 1000x factor that turned every BLINK's
             * intended ~10 ms pre-TX sleep into a ~10 s one, starving the
             * beacon-RX loop long enough to miss 3 consecutive beacons and
             * force a SCAN/rejoin every cycle. Confirmed via RTT: ticks_left
             * was consistently ~2.577e6 (a genuine ~10.3 ms) while the old
             * formula reported sleep_ms=10330. */
            sleep_ms = (uint32_t)(((int64_t)ticks_left * 4006) / 1000000000);
        }
        /* Leave BLINK_POLL_MARGIN_MS for the busy-poll below to actually
         * catch TXFRS -- sleeping all the way to tx_at would leave no slack
         * for scheduling jitter on the WAKE side (this thread's own
         * k_sleep() has no delayed-TX-grade precision; the DW3000 fires
         * exactly on time regardless). */
        if (sleep_ms > BLINK_POLL_MARGIN_MS) {
            k_sleep(K_MSEC(sleep_ms - BLINK_POLL_MARGIN_MS));
        }
    }

    /* ~(BLINK_POLL_MARGIN_MS + this frame's own airtime + slack) at 100 us a
     * step. Covers the immediate-TX case too: tx_at == 0 skips the sleep
     * above entirely and this loop behaves exactly as it did before this
     * task, since BLINK_POLL_MARGIN_MS was never subtracted from anything. */
    for (int i = 0; i < 80; i++) {
        if (dwt_readsysstatuslo() & DWT_INT_TXFRS_BIT_MASK) {
            dwt_writesysstatuslo(DWT_INT_TXFRS_BIT_MASK);
            return;
        }
        k_busy_wait(100);
    }
    dwt_forcetrxoff();
    dwt_writesysstatuslo(SYS_STATUS_ALL_RX_TO | SYS_STATUS_ALL_RX_ERR);
}

static void ss_twr_fn(void *p1, void *p2, void *p3)
{
    ARG_UNUSED(p1); ARG_UNUSED(p2); ARG_UNUSED(p3);

    dwt_setcallbacks(cb_txdone, cb_rxok, cb_rxto, cb_rxerr, NULL, NULL, NULL);
    port_set_dwic_isr(dwt_isr);

    dwt_setrxaftertxdelay(POLL_TX_TO_RESP_RX_DLY_UUS);
    dwt_setrxtimeout(RESP_RX_TIMEOUT_UUS);
    dwt_setpreambledetecttimeout(PRE_TIMEOUT);

    if (cal_is_valid()) {
        uint16_t tx, rx;

        cal_get_ant_dly(&tx, &rx);
        dwt_settxantennadelay(tx);
        dwt_setrxantennadelay(rx);
        twr_log("SS-TWR start\n");
    } else {
        twr_log("CAL REQUIRED\n");
    }

    /* One-time DW3000 setup for production ranging (uwb_mpoll_exchange(),
     * driven by uwb_net_runner.c's own thread) and, in the calibration
     * image, for cal_run.c's polling-based exchanges -- neither depends on
     * this thread running any further. See
     * docs/superpowers/specs/2026-08-20-cal-image-rewrite-design.md. */
    k_sleep(K_FOREVER);
}

/* Compatibility shim: motion.c calls this; route to the runner's motion API,
 * which applies the tier hysteresis and the coverage-ladder reset. */
void uwb_set_moving(bool moving)
{
    /* Raw state, not a tier: uwb_net_tier_filter() in the runner owns the
     * hysteresis now (design §6.2), and it needs the edge rather than a
     * conclusion already drawn from it. */
    uwb_net_set_moving(moving);
    /* The tier is only read at the top of the runner's loop, and the loop can
     * be parked in a multi-second skip. Wake it so the new cadence starts now
     * rather than at the end of the skip -- the tag would otherwise be well
     * into motion before it began ranging at the moving rate. Called from the
     * accelerometer's GPIO ISR; uwb_net_runner_wake() is ISR-safe. */
    uwb_net_runner_wake();
}

size_t uwb_ss_stack_unused(void)
{
    size_t unused = 0;

    if (k_thread_stack_space_get(&ss_twr_tid, &unused) != 0) {
        return 0;   /* CONFIG_INIT_STACKS off, or thread not started */
    }
    return unused;
}

size_t uwb_ss_ble_stack_unused(void)
{
    size_t unused = 0;

    if (k_thread_stack_space_get(&ss_ble_tx_tid, &unused) != 0) {
        return 0;
    }
    return unused;
}

void uwb_ss_initiator_start(void)
{
    k_thread_create(&ss_ble_tx_tid, ss_ble_tx_stack,
                    K_THREAD_STACK_SIZEOF(ss_ble_tx_stack),
                    ble_tx_fn,  NULL, NULL, NULL,
                    BLE_TX_PRIO, 0, K_NO_WAIT);
    /* Named so a fatal error can say which thread died -- see `fault`. */
    k_thread_name_set(&ss_ble_tx_tid, "bletx");

    k_thread_create(&ss_twr_tid, ss_twr_stack,
                    K_THREAD_STACK_SIZEOF(ss_twr_stack),
                    ss_twr_fn, NULL, NULL, NULL,
                    SS_TWR_PRIO, 0, K_NO_WAIT);
    k_thread_name_set(&ss_twr_tid, "sstwr");
}
