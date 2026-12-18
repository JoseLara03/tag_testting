/* Pure multi-poll core for the tag: per-response delays, SS-TWR range,
 * RX level and statistics. No Zephyr, no radio. */
#ifndef MPOLL_CORE_H
#define MPOLL_CORE_H

#include <stdbool.h>
#include <stdint.h>

#define MPOLL_MAX               4
/* T4, bench 2026-12-18 with the polled SPI (8ee2f8b): RX -> re-arm is 142 us,
 * so a 300 us gap holds every response (556/556 on each live anchor; it was
 * 800 while the re-arm took ~490 us). The first response needs 1600 uus: at
 * 1000 the anchor misses its delayed TX for index 0 (0/207; 1300: 127/141;
 * 1600: 156/156). Change the two together: see mpoll_delays_fit(). */
#define MPOLL_BASE_UUS          1600u
#define MPOLL_RESP_AIRTIME_NS   498066u
#define MPOLL_GAP_US_DEFAULT    300u
#define MPOLL_GAP_US_MIN        40u
#define MPOLL_GAP_US_MAX        2000u
#define MPOLL_RANGE_NONE        0xFFFFu
#define MPOLL_RANGE_SAT         0xFFFEu

/* ceil((AIRTIME_NS + gap_us*1000) * 1000 / 1025641) */
uint16_t mpoll_step_uus(uint16_t gap_us);
/* out[i] = BASE + i * step */
void mpoll_delays(uint16_t gap_us, uint8_t n, uint16_t out[]);
/* Same with a runtime base (`mp base`). The anchors accept 650..5000 uus. */
void mpoll_delays_base(uint16_t base_uus, uint16_t gap_us, uint8_t n, uint16_t out[]);
/* Runtime knobs. Base: below ~900 the RX-on instant would precede the end of the
 * 4-anchor poll. rxm = how long RX is on before the first response preamble. */
#define MPOLL_BASE_UUS_MIN      900u
#define MPOLL_BASE_UUS_MAX      3000u
#define MPOLL_RXM_UUS_MAX       600u
bool mpoll_base_ok(uint32_t base_uus);
/* Largest response delay an anchor accepts (ANCLA: 650..5000 uus); a later
 * one is refused there and reads as silence here. */
#define MPOLL_DELAY_UUS_MAX     5000u
/* True when the last of n delays (base + (n-1) * step(gap)) is <= the max. */
bool mpoll_delays_fit(uint32_t base_uus, uint32_t gap_us, uint8_t n);
bool mpoll_rxm_ok(uint32_t margin_uus);
/* dwt_setrxaftertxdelay() value (counted from the END of the poll TX):
 * base - resp_shr - poll_tail - margin. Negative when infeasible. */
int32_t mpoll_rx_delay_uus(uint32_t base_uus, uint32_t resp_shr_uus,
			   uint32_t poll_tail_uus, uint32_t margin_uus);
/* Same SS-TWR formula as do_one_range_anchor(). */
float mpoll_range_m(uint32_t poll_tx_lo32, uint32_t resp_rx_lo32,
		    uint32_t poll_rx_lo32, uint32_t resp_tx_lo32,
		    int32_t clk_off_raw);
/* <0 -> 0; >= 65.534 m -> MPOLL_RANGE_SAT; else rounded mm. */
uint16_t mpoll_range_to_mm(float r_m);
/* Port of ANCLA apos_probe_level_x10(); false if power or accum is 0. */
bool mpoll_level_x10(uint32_t power, uint16_t accum, int16_t *out);
/* Level (dB x10) straight from the two raw CIA registers the reduced read
 * fetches: IP_DIAG_1 (0xC002C; channel area = bits [16:0]) and IP_DIAG_12
 * (0xC0058; accumulated symbols = bits [11:0]). The masks are the ones
 * dwt_readdiagnostics() applies, so the result equals the full-diagnostics path
 * bit for bit (tests/mpoll_core). 0 on success, -EINVAL on a NULL out or a zero
 * power/count (same cases mpoll_level_x10() refuses). */
/* The two registers the reduced read fetches (IP_DIAG_1 / IP_DIAG_12). */
#define MPOLL_REG_IP_DIAG_1   0xC002Cu
#define MPOLL_REG_IP_DIAG_12  0xC0058u
/* 2-byte DW3000 SPI header for a READ of register id `reg` (file = reg >> 16,
 * offset = reg & 0x7F), the encoding dwt_xfer3xxx() produces. Returns the
 * header length (2) or -EINVAL for a register file above 0x1F. */
int  mpoll_dw_read_header(uint32_t reg, uint8_t hdr[2]);
int  mpoll_level_from_cia(uint32_t ip_diag_1, uint32_t ip_diag_12, int16_t *level_dbm10);

struct mpoll_stats {
	uint32_t ok[MPOLL_MAX], miss[MPOLL_MAX];
	uint32_t solve_n, solve_min_us, solve_max_us;
	uint64_t solve_sum_us;
	/* Exchanges where index 0 (the first response, at the base delay) was NOT
	 * answered, and what the receiver saw before the first matching response
	 * (a miss with several bits counts in each; none = nothing at all). */
	uint32_t e0_miss, e0_none, e0_phe, e0_fce, e0_sto, e0_oth, e0_fgn;
};
/* Bits of the "seen before the first response" mask. */
#define MPOLL_E0_PHE      0x01u   /* PHR error */
#define MPOLL_E0_FCE      0x02u   /* FCS or Reed-Solomon error */
#define MPOLL_E0_SFDTO    0x04u   /* SFD timeout (noise preamble, no SFD) */
#define MPOLL_E0_OTHER    0x08u   /* any other RX error / timeout bit */
#define MPOLL_E0_FOREIGN  0x10u   /* a good frame that was not our RESP7 */
void mpoll_stats_e0(struct mpoll_stats *s, uint8_t seen_mask, bool idx0_ok);
void mpoll_stats_reset(struct mpoll_stats *s);
/* bit i of ok_mask = index i answered */
void mpoll_stats_note(struct mpoll_stats *s, uint8_t n_polled, uint8_t ok_mask);
void mpoll_stats_solve(struct mpoll_stats *s, uint32_t us);

#endif
