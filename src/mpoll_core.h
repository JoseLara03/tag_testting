/* Pure multi-poll core for the tag: per-response delays, SS-TWR range,
 * RX level and statistics. No Zephyr, no radio. */
#ifndef MPOLL_CORE_H
#define MPOLL_CORE_H

#include <stdbool.h>
#include <stdint.h>

#define MPOLL_MAX               4
#define MPOLL_BASE_UUS          1000u
#define MPOLL_RESP_AIRTIME_NS   498066u
#define MPOLL_GAP_US_DEFAULT    800u  /* bench 2026-12-18: the polled capture needs >300 us to re-arm; 800 gave 3-4 of 4 */
#define MPOLL_GAP_US_MIN        40u
#define MPOLL_GAP_US_MAX        2000u
#define MPOLL_RANGE_NONE        0xFFFFu
#define MPOLL_RANGE_SAT         0xFFFEu

/* ceil((AIRTIME_NS + gap_us*1000) * 1000 / 1025641) */
uint16_t mpoll_step_uus(uint16_t gap_us);
/* out[i] = BASE + i * step */
void mpoll_delays(uint16_t gap_us, uint8_t n, uint16_t out[]);
/* Same SS-TWR formula as do_one_range_anchor(). */
float mpoll_range_m(uint32_t poll_tx_lo32, uint32_t resp_rx_lo32,
		    uint32_t poll_rx_lo32, uint32_t resp_tx_lo32,
		    int32_t clk_off_raw);
/* <0 -> 0; >= 65.534 m -> MPOLL_RANGE_SAT; else rounded mm. */
uint16_t mpoll_range_to_mm(float r_m);
/* Port of ANCLA apos_probe_level_x10(); false if power or accum is 0. */
bool mpoll_level_x10(uint32_t power, uint16_t accum, int16_t *out);

struct mpoll_stats {
	uint32_t ok[MPOLL_MAX], miss[MPOLL_MAX];
	uint32_t solve_n, solve_min_us, solve_max_us;
	uint64_t solve_sum_us;
};
void mpoll_stats_reset(struct mpoll_stats *s);
/* bit i of ok_mask = index i answered */
void mpoll_stats_note(struct mpoll_stats *s, uint8_t n_polled, uint8_t ok_mask);
void mpoll_stats_solve(struct mpoll_stats *s, uint32_t us);

#endif
