#include <math.h>
#include <stdio.h>

#include "anchor_tab.h"

static int g_fail;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); g_fail++; } } while (0)

static void hear(struct anchor_tab *t, uint16_t a, int16_t lv)
{
	anchor_tab_heard(t, a, (int32_t)a * 1000, 0, 0, lv);
}

static void test_select_order(void)
{
	struct anchor_tab t;
	uint16_t out[MPOLL_MAX];
	int16_t lv[5] = { -700, -800, -650, -900, -750 };

	anchor_tab_init(&t);
	anchor_tab_round_begin(&t);
	for (int i = 0; i < 5; i++) {
		hear(&t, (uint16_t)(i + 1), lv[i]);
	}
	anchor_tab_round_end(&t);
	CHECK(anchor_tab_select(&t, out) == 4);
	CHECK(out[0] == 3 && out[1] == 1 && out[2] == 5 && out[3] == 2);
}

static void test_ema(void)
{
	struct anchor_tab t;

	anchor_tab_init(&t);
	hear(&t, 1, -700);
	hear(&t, 1, -800);
	CHECK(fabsf(t.e[0].ema_x10 - -730.0f) < 0.01f);
}

static void test_unknown_level(void)
{
	struct anchor_tab t;
	float x, y;

	anchor_tab_init(&t);
	hear(&t, 1, -700);
	anchor_tab_heard(&t, 1, 5000, 6000, 0, ANCHOR_TAB_LEVEL_UNKNOWN);
	CHECK(fabsf(t.e[0].ema_x10 - -700.0f) < 0.01f);
	CHECK(anchor_tab_pos_m(&t, 1, &x, &y) && x == 5.0f && y == 6.0f);
}

static void test_evict(void)
{
	struct anchor_tab t;
	uint16_t out[MPOLL_MAX];

	anchor_tab_init(&t);
	hear(&t, 1, -700);
	hear(&t, 2, -800);
	for (int i = 0; i < ANCHOR_TAB_EVICT_MISSES; i++) {
		anchor_tab_round_begin(&t);
		hear(&t, 2, -800);
		anchor_tab_round_end(&t);
	}
	CHECK(anchor_tab_select(&t, out) == 1 && out[0] == 2);
}

static void test_full_replace(void)
{
	struct anchor_tab t;
	uint16_t out[MPOLL_MAX];

	anchor_tab_init(&t);
	for (int i = 0; i < ANCHOR_TAB_MAX; i++) {
		hear(&t, (uint16_t)(i + 1), (int16_t)(-700 - 10 * i));
	}
	hear(&t, 9, -600);	/* lowest is addr 8 (-770) */
	CHECK(anchor_tab_select(&t, out) == 4 && out[0] == 9);
	CHECK(!anchor_tab_pos_m(&t, 8, &(float){0}, &(float){0}));
}

static void test_pos(void)
{
	struct anchor_tab t;
	float x = 0, y = 0;

	anchor_tab_init(&t);
	anchor_tab_heard(&t, 7, 1000, -2000, 0, -700);
	CHECK(anchor_tab_pos_m(&t, 7, &x, &y) && x == 1.0f && y == -2.0f);
	CHECK(!anchor_tab_pos_m(&t, 8, &x, &y));
}

int main(void)
{
	test_select_order();
	test_ema();
	test_unknown_level();
	test_evict();
	test_full_replace();
	test_pos();
	if (g_fail) {
		printf("anchor_tab: %d FAILED\n", g_fail);
		return 1;
	}
	printf("anchor_tab: ALL TESTS PASSED\n");
	return 0;
}
