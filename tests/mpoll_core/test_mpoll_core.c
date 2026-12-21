#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#include "mpoll_core.h"

static int fails;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); fails++; } } while (0)

#define TU (1.0 / 499.2e6 / 128.0)
#define C  299702547.0

static void test_step_and_delays(void)
{
	uint16_t d[4];

	CHECK(mpoll_step_uus(60) == 545);
	CHECK(mpoll_step_uus(40) == 525);
	mpoll_delays_base(1000, 60, 4, d);
	CHECK(d[0] == 1000 && d[1] == 1545 && d[2] == 2090 && d[3] == 2635);
	mpoll_delays(60, 4, d);   /* the compiled default base */
	CHECK(d[0] == MPOLL_BASE_UUS && d[3] == MPOLL_BASE_UUS + 3u * 545u);
}

/* T4 (bench 2026-12-18, polled SPI): RX -> re-arm 142 us, so a 300 us gap holds
 * every response (556/556); index 0 needs a 1600 uus first-response delay
 * (1000: 0/207, 1300: 127/141, 1600: 156/156 -- the anchor does not arm its
 * delayed TX in time). Both together keep the last delay inside the anchors'
 * 5000 uus limit; 1600 with the old 800 us gap would not. */
static void test_t4_defaults_and_fit(void)
{
	uint16_t d[4];

	CHECK(MPOLL_GAP_US_DEFAULT == 300u);
	CHECK(MPOLL_BASE_UUS == 1600u);
	CHECK(mpoll_step_uus(300) == 779);
	mpoll_delays(MPOLL_GAP_US_DEFAULT, 4, d);
	CHECK(d[0] == 1600 && d[3] == 1600 + 3 * 779);
	CHECK(MPOLL_DELAY_UUS_MAX == 5000u);
	CHECK(mpoll_delays_fit(MPOLL_BASE_UUS, MPOLL_GAP_US_DEFAULT, MPOLL_MAX));
	CHECK(!mpoll_delays_fit(1600, 800, 4));        /* 1600 + 3 * 1266 = 5398 */
	CHECK(mpoll_delays_fit(1600, 800, 3));         /* 1600 + 2 * 1266 = 4132 */
	CHECK(mpoll_delays_fit(1000, 800, 4));         /* 4798, the old default pair */
	CHECK(mpoll_delays_fit(MPOLL_BASE_UUS_MAX, 40, 1));
	CHECK(!mpoll_delays_fit(3000, 2000, 2));       /* 3000 + 2436 */
	CHECK(mpoll_delays_fit(1600, 300, 0));         /* nothing to send fits */
}

static void test_range_basic(void)
{
	float r = mpoll_range_m(1000u, 1000u + 65536000u + 426u, 50000u,
				50000u + 65536000u, 0);

	CHECK(fabs((double)r - 213.0 * TU * C) < 1e-3);
}

static void test_range_wrap(void)
{
	uint32_t ptx = 0xFFFFFF00u;
	float r = mpoll_range_m(ptx, ptx + 65536000u + 426u, 50000u,
				50000u + 65536000u, 0);

	CHECK(fabs((double)r - 213.0 * TU * C) < 1e-3);
}

static void test_range_to_mm(void)
{
	CHECK(mpoll_range_to_mm(-0.2f) == 0);
	CHECK(mpoll_range_to_mm(1.2345f) == 1235);
	CHECK(mpoll_range_to_mm(70.0f) == 0xFFFE);
	CHECK(mpoll_range_to_mm(65.534f) == 0xFFFE);
}

static void test_level(void)
{
	int16_t v = 0;

	CHECK(!mpoll_level_x10(0, 200, &v));
	CHECK(!mpoll_level_x10(1000000, 0, &v));
	CHECK(mpoll_level_x10(1000000, 200, &v));
	CHECK(v == -565);
}

static void test_stats(void)
{
	struct mpoll_stats s;

	mpoll_stats_reset(&s);
	mpoll_stats_note(&s, 4, 0xB);
	CHECK(s.ok[0] == 1 && s.ok[1] == 1 && s.ok[2] == 0 && s.ok[3] == 1);
	CHECK(s.miss[0] == 0 && s.miss[1] == 0 && s.miss[2] == 1 && s.miss[3] == 0);
	mpoll_stats_solve(&s, 300);
	mpoll_stats_solve(&s, 500);
	CHECK(s.solve_min_us == 300 && s.solve_max_us == 500);
	CHECK(s.solve_sum_us == 800 && s.solve_n == 2);
}

/* Reference: what the runner did before the reduced read. dwt_readdiagnostics()
 * assembles ipatovPower = IP_DIAG_1 & 0x1FFFF and ipatovAccumCount =
 * IP_DIAG_12 & 0xFFF (dw3000_device.c, ull_readdiagnostics) and the level is
 * ANCLA's apos_probe_level_x10(): 10 log10(P 2^17 / N^2) - 121.7, x10, rounded.
 * Copied here on purpose, independent of mpoll_level_x10(). */
static int ref_level(uint32_t ip_diag_1, uint32_t ip_diag_12, int *lvl)
{
	uint32_t power = ip_diag_1 & 0x1FFFFu;
	uint32_t n     = ip_diag_12 & 0xFFFu;

	if (power == 0u || n == 0u) {
		return 0;
	}
	double dbm = 10.0 * log10((double)power * 131072.0 / ((double)n * (double)n)) - 121.7;
	long v = lround(dbm * 10.0);

	if (v < -30000) { v = -30000; }
	if (v > 30000) { v = 30000; }
	*lvl = (int)v;
	return 1;
}

static void test_level_matches_full_diag(void)
{
	/* 20 register pairs, including garbage in the bits the masks drop and the
	 * degenerate zero cases. */
	static const uint32_t p[20] = {
		1u, 17u, 500u, 4096u, 12000u, 65535u, 131071u, 100000u, 33u, 7777u,
		0xFFFE0000u | 5000u, 0xABCD0000u | 90000u, 0x00020000u, 0u, 25000u,
		321u, 99999u, 1234u, 54321u, 131071u };
	static const uint32_t a[20] = {
		1u, 64u, 225u, 256u, 128u, 4095u, 250u, 230u, 1u, 100u,
		0xF000u | 226u, 0x1000u | 255u, 100u, 200u, 0u,
		0xFFFFF000u | 120u, 77u, 3333u, 4000u, 4095u };

	for (unsigned i = 0; i < 20; i++) {
		int     ref = 0;
		int16_t got = 0;
		int     have_ref = ref_level(p[i], a[i], &ref);
		int     rc = mpoll_level_from_cia(p[i], a[i], &got);

		CHECK((rc == 0) == (have_ref != 0));
		if (have_ref && rc == 0) {
			CHECK((int)got == ref);   /* identical dBm x10, error 0 */
		}
	}
	CHECK(mpoll_level_from_cia(1u, 1u, NULL) != 0);
}

/* DW3000 SPI read header for a register id, as dwt_xfer3xxx() builds it
 * (file = id >> 16, offset = id & 0x7F, EAMRW 0x40, read mode 0): the two
 * registers of the reduced level read. */
static void test_read_header(void)
{
	uint8_t h[2];

	CHECK(mpoll_dw_read_header(MPOLL_REG_IP_DIAG_1, h) == 2);
	CHECK(h[0] == 0x58u && h[1] == 0xB0u);
	CHECK(mpoll_dw_read_header(MPOLL_REG_IP_DIAG_12, h) == 2);
	CHECK(h[0] == 0x59u && h[1] == 0x60u);
	/* The 128 B probe of `mp spi` starts at the file base 0xC0000 (offset 0). */
	CHECK(mpoll_dw_read_header(0xC0000u, h) == 2);
	CHECK(h[0] == 0x58u && h[1] == 0x00u);
	CHECK(mpoll_dw_read_header(0x1FFFFFFu, h) < 0);   /* file > 0x1F */
}

static void test_base_and_rx_delay(void)
{
	uint16_t d[4];

	mpoll_delays_base(1300, 60, 4, d);
	CHECK(d[0] == 1300 && d[1] == 1845 && d[2] == 2390 && d[3] == 2935);
	mpoll_delays_base(1000, 60, 4, d);
	CHECK(d[0] == 1000 && d[3] == 2635);
	/* default build: n=4, 31 B + FCS -> tail 352; 1000-262-352-250 */
	CHECK(mpoll_rx_delay_uus(1000, 262, 352, 250) == 136);
	CHECK(mpoll_rx_delay_uus(1300, 262, 352, 250) == 436);
	CHECK(mpoll_rx_delay_uus(1000, 262, 352, 0) == 386);
	/* infeasible -> negative, the caller clamps */
	CHECK(mpoll_rx_delay_uus(700, 262, 352, 250) < 0);
	CHECK(mpoll_base_ok(MPOLL_BASE_UUS_MIN) && mpoll_base_ok(MPOLL_BASE_UUS_MAX));
	CHECK(!mpoll_base_ok(MPOLL_BASE_UUS_MIN - 1u) && !mpoll_base_ok(MPOLL_BASE_UUS_MAX + 1u));
	CHECK(mpoll_rxm_ok(0) && mpoll_rxm_ok(MPOLL_RXM_UUS_MAX) && !mpoll_rxm_ok(MPOLL_RXM_UUS_MAX + 1u));
}

static void test_e0_stats(void)
{
	struct mpoll_stats s;

	mpoll_stats_reset(&s);
	mpoll_stats_e0(&s, 0u, true);               /* index 0 answered: nothing counted */
	CHECK(s.e0_miss == 0 && s.e0_none == 0 && s.e0_phe == 0 && s.e0_fce == 0 &&
	      s.e0_sto == 0 && s.e0_oth == 0 && s.e0_fgn == 0);
	mpoll_stats_e0(&s, 0u, false);              /* missed, nothing heard */
	CHECK(s.e0_none == 1);
	mpoll_stats_e0(&s, MPOLL_E0_PHE | MPOLL_E0_SFDTO, false);   /* each bit counts */
	CHECK(s.e0_phe == 1 && s.e0_sto == 1 && s.e0_none == 1);
	mpoll_stats_e0(&s, MPOLL_E0_FCE | MPOLL_E0_OTHER | MPOLL_E0_FOREIGN, false);
	CHECK(s.e0_fce == 1 && s.e0_oth == 1 && s.e0_fgn == 1);
	mpoll_stats_e0(&s, MPOLL_E0_PHE, true);     /* answered despite noise: not a miss */
	CHECK(s.e0_phe == 1);
	CHECK(s.e0_miss == 3);
	mpoll_stats_reset(&s);
	CHECK(s.e0_miss == 0 && s.e0_phe == 0);
}

int main(void)
{
	test_base_and_rx_delay();
	test_t4_defaults_and_fit();
	test_e0_stats();
	test_step_and_delays();
	test_range_basic();
	test_range_wrap();
	test_range_to_mm();
	test_level();
	test_level_matches_full_diag();
	test_read_header();
	test_stats();
	if (fails) {
		printf("mpoll_core: %d FAILED\n", fails);
		return 1;
	}
	printf("mpoll_core: ALL TESTS PASSED\n");
	return 0;
}
