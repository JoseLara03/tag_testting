#include "mpoll_core.h"

#include <errno.h>
#include <math.h>
#include <string.h>

#define DWT_TIME_UNITS_D  (1.0 / 499.2e6 / 128.0)
#define SPEED_OF_LIGHT_D  299702547.0

uint16_t mpoll_step_uus(uint16_t gap_us)
{
	uint64_t num = ((uint64_t)MPOLL_RESP_AIRTIME_NS + (uint64_t)gap_us * 1000u) * 1000u;

	return (uint16_t)((num + 1025640u) / 1025641u);
}

void mpoll_delays(uint16_t gap_us, uint8_t n, uint16_t out[])
{
	uint16_t step = mpoll_step_uus(gap_us);

	for (uint8_t i = 0; i < n; i++) {
		out[i] = (uint16_t)(MPOLL_BASE_UUS + (uint32_t)i * step);
	}
}

float mpoll_range_m(uint32_t poll_tx_lo32, uint32_t resp_rx_lo32,
		    uint32_t poll_rx_lo32, uint32_t resp_tx_lo32,
		    int32_t clk_off_raw)
{
	double ratio = ((double)clk_off_raw) / (double)(1u << 26);
	int32_t rtd_init = (int32_t)(resp_rx_lo32 - poll_tx_lo32);
	int32_t rtd_resp = (int32_t)(resp_tx_lo32 - poll_rx_lo32);
	double tof = ((rtd_init - rtd_resp * (1 - ratio)) / 2.0) * DWT_TIME_UNITS_D;

	return (float)(tof * SPEED_OF_LIGHT_D);
}

uint16_t mpoll_range_to_mm(float r_m)
{
	if (!(r_m > 0.0f)) {
		return 0;
	}
	if (r_m >= 65.534f) {
		return MPOLL_RANGE_SAT;
	}
	long v = lroundf(r_m * 1000.0f);

	if (v < 0) {
		return 0;
	}
	if (v > (long)MPOLL_RANGE_SAT) {
		return MPOLL_RANGE_SAT;
	}
	return (uint16_t)v;
}

bool mpoll_level_x10(uint32_t power, uint16_t accum, int16_t *out)
{
	if (power == 0u || accum == 0u || out == NULL) {
		return false;
	}
	double n = (double)accum;
	double dbm = 10.0 * log10((double)power * 131072.0 / (n * n)) - 121.7;
	long v = lround(dbm * 10.0);

	if (v < -30000) {
		v = -30000;
	} else if (v > 30000) {
		v = 30000;
	}
	*out = (int16_t)v;
	return true;
}

int mpoll_dw_read_header(uint32_t reg, uint8_t hdr[2])
{
	uint32_t file = (reg >> 16) & 0xFFFFu;
	uint32_t off  = reg & 0x7Fu;

	if (hdr == NULL || file > 0x1Fu) {
		return -EINVAL;
	}
	uint16_t addr = (uint16_t)((file << 9) | (off << 2));

	hdr[0] = (uint8_t)((addr >> 8) | 0x40u);   /* EAMRW, read */
	hdr[1] = (uint8_t)(addr & 0xFFu);
	return 2;
}

int mpoll_level_from_cia(uint32_t ip_diag_1, uint32_t ip_diag_12, int16_t *level_dbm10)
{
	if (level_dbm10 == NULL) {
		return -EINVAL;
	}
	return mpoll_level_x10(ip_diag_1 & 0x1FFFFu, (uint16_t)(ip_diag_12 & 0xFFFu),
			       level_dbm10) ? 0 : -EINVAL;
}

void mpoll_stats_reset(struct mpoll_stats *s)
{
	if (s != NULL) {
		memset(s, 0, sizeof(*s));
	}
}

void mpoll_stats_note(struct mpoll_stats *s, uint8_t n_polled, uint8_t ok_mask)
{
	if (s == NULL) {
		return;
	}
	if (n_polled > MPOLL_MAX) {
		n_polled = MPOLL_MAX;
	}
	for (uint8_t i = 0; i < n_polled; i++) {
		if (ok_mask & (1u << i)) {
			s->ok[i]++;
		} else {
			s->miss[i]++;
		}
	}
}

void mpoll_stats_solve(struct mpoll_stats *s, uint32_t us)
{
	if (s == NULL) {
		return;
	}
	if (s->solve_n == 0 || us < s->solve_min_us) {
		s->solve_min_us = us;
	}
	if (us > s->solve_max_us) {
		s->solve_max_us = us;
	}
	s->solve_sum_us += us;
	s->solve_n++;
}
