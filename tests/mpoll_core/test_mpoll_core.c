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
	mpoll_delays(60, 4, d);
	CHECK(d[0] == 1000 && d[1] == 1545 && d[2] == 2090 && d[3] == 2635);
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

int main(void)
{
	test_step_and_delays();
	test_range_basic();
	test_range_wrap();
	test_range_to_mm();
	test_level();
	test_stats();
	if (fails) {
		printf("mpoll_core: %d FAILED\n", fails);
		return 1;
	}
	printf("mpoll_core: ALL TESTS PASSED\n");
	return 0;
}
