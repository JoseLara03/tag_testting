/* Host tests for src/resv_due.{c,h}. */
#include <stdio.h>
#include "resv_due.h"

static int g_fail;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); g_fail++; } } while (0)

static struct twr_resv R(uint8_t a, uint8_t b, uint16_t ph, uint16_t p)
{
	struct twr_resv r = { .slot_a = a, .slot_b = b, .phase = ph, .period_sf = p };
	return r;
}

static void test_units(void)
{
	CHECK(resv_period_sf(0) == 0);
	CHECK(resv_period_sf(3001) == 0);
	CHECK(resv_period_sf(1) == 1);      /* 100 ms: one superframe, two slots */
	CHECK(resv_period_sf(2) == 1);      /* 200 ms */
	CHECK(resv_period_sf(3) == 2);      /* 300 ms rounds UP to 400 ms */
	CHECK(resv_period_sf(10) == 5);     /* 2 s */
	CHECK(resv_period_sf(3000) == 1500);/* 300 s */
	CHECK(resv_slots(1) == 2 && resv_slots(2) == 1 && resv_slots(3000) == 1);
	CHECK(resv_slots(0) == 0);
}

static void test_ratio_lease(void)
{
	CHECK(resv_ratio(2, 50) == 25);     /* 1 sf moving, 25 sf static */
	CHECK(resv_ratio(10, 50) == 5);
	CHECK(resv_ratio(10, 30) == 3);     /* 5 sf -> 15 sf */
	CHECK(resv_ratio(10, 22) == 3);     /* 5 -> 11: ceil(11/5) = 3: never faster than asked */
	CHECK(resv_ratio(50, 10) == 1);     /* static faster than moving: no ratio */
	CHECK(resv_ratio(0, 50) == 1);
	CHECK(resv_lease_sf(50) == 79);     /* 3*25+4 = 79 > 75 */
	CHECK(resv_lease_sf(2) == 75);      /* floor */
	CHECK(resv_lease_sf(3000) == 4504); /* 3 x 1500 + 4: ~15 min */
	CHECK(resv_lease_sf(0) == 75);
	CHECK(resv_lease_sf(3000) >= 3u * resv_period_sf(3000));
}

static void test_due(void)
{
	struct twr_resv r = R(3, 0xFF, 2, 5);
	CHECK(resv_valid(&r));
	CHECK(!resv_due(&r, 0, 1, true));
	CHECK(resv_due(&r, 2, 1, true));
	CHECK(resv_due(&r, 7, 1, true));
	CHECK(!resv_due(&r, 8, 1, true));
	CHECK(resv_due(&r, 0xFFFFFFFFu - 2u, 1, true) == (((0xFFFFFFFFu - 2u) % 5) == 2));
	/* phase >= period is reduced modulo the period. */
	struct twr_resv q = R(0, 0xFF, 12, 5);
	CHECK(resv_due(&q, 2, 1, true));
	/* STATIC: one occurrence in 3 (n = fc / period). fc 2 -> n 0, 7 -> 1, 12 -> 2, 17 -> 3. */
	CHECK(resv_due(&r, 2, 3, false));
	CHECK(!resv_due(&r, 7, 3, false));
	CHECK(!resv_due(&r, 12, 3, false));
	CHECK(resv_due(&r, 17, 3, false));
	CHECK(resv_due(&r, 7, 3, true));    /* MOVING ignores the ratio */
	struct twr_resv bad = R(0xFF, 0xFF, 0, 5);
	CHECK(!resv_valid(&bad) && !resv_due(&bad, 0, 1, true));
	struct twr_resv z = R(1, 0xFF, 0, 0);
	CHECK(!resv_valid(&z) && resv_next_due(&z, 5, 1, true) == 0);
}

static void test_next_due_matches_due(void)
{
	for (uint16_t p = 1; p <= 30; p++) {
		for (uint16_t ph = 0; ph < p; ph += (p > 6 ? 5 : 1)) {
			for (uint16_t ratio = 1; ratio <= 4; ratio++) {
				for (int mv = 0; mv < 2; mv++) {
					struct twr_resv r = R(1, 0xFF, ph, p);
					for (uint32_t fc = 0; fc < 150; fc++) {
						uint32_t d = resv_next_due(&r, fc, ratio, mv != 0);
						CHECK(d >= 1);
						CHECK(resv_due(&r, fc + d, ratio, mv != 0));
						for (uint32_t k = 1; k < d; k++) {
							CHECK(!resv_due(&r, fc + k, ratio, mv != 0));
						}
						if (g_fail) { return; }
					}
				}
			}
		}
	}
}

int main(void)
{
	test_units();
	test_ratio_lease();
	test_due();
	test_next_due_matches_due();
	printf(g_fail ? "FAILED %d\n" : "ok\n", g_fail);
	return g_fail != 0;
}
