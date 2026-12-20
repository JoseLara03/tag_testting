#include <math.h>
#include <stdio.h>

#include "anchor_tab.h"
#include "sf_sync.h"

static int g_fail;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); g_fail++; } } while (0)

static void hear(struct anchor_tab *t, uint16_t a, int16_t lv)
{
	anchor_tab_heard(t, a, 2, 0u, (int32_t)a * 1000, 0, 0, lv);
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
	anchor_tab_heard(&t, 1, 2, 0u, 5000, 6000, 0, ANCHOR_TAB_LEVEL_UNKNOWN);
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
	for (int i = 0; i < ANCHOR_TAB_EVICT_ROUNDS; i++) {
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
	anchor_tab_heard(&t, 7, 2, 0u, 1000, -2000, 0, -700);
	CHECK(anchor_tab_pos_m(&t, 7, &x, &y) && x == 1.0f && y == -2.0f);
	CHECK(!anchor_tab_pos_m(&t, 8, &x, &y));
}

static void put(struct anchor_tab *t, uint16_t a, uint8_t hop, int32_t x, int32_t y, int16_t lv)
{
	anchor_tab_heard(t, a, hop, 0u, x, y, 0, lv);
}

static void test_reporter_lowest_hop(void)
{
	struct anchor_tab t;
	uint16_t out[MPOLL_MAX];

	anchor_tab_init(&t);
	put(&t, 1, 2, 0, 0, -600);
	put(&t, 2, 2, 4000, 0, -650);
	put(&t, 3, 1, 4000, 4000, -800);	/* weakest but lowest hop */
	put(&t, 4, 2, 0, 4000, -700);
	CHECK(anchor_tab_select(&t, out) == 4);
	CHECK(out[0] == 3 && out[1] == 1 && out[2] == 2 && out[3] == 4);
	/* tie on hop: higher ema, then lower addr */
	anchor_tab_init(&t);
	put(&t, 5, 1, 0, 0, -700);
	put(&t, 2, 1, 4000, 0, -700);
	put(&t, 7, 1, 0, 4000, -600);
	CHECK(anchor_tab_select(&t, out) == 3 && out[0] == 7 && out[1] == 2 && out[2] == 5);
}

static void test_spread_replaces_weakest(void)
{
	struct anchor_tab t;
	uint16_t out[MPOLL_MAX];

	anchor_tab_init(&t);
	for (uint16_t a = 1; a <= 4; a++) {	/* four collinear, strongest */
		put(&t, a, 2, (int32_t)a * 2000, 0, (int16_t)(-600 - 10 * a));
	}
	put(&t, 5, 2, 3000, 3000, -900);	/* off the line, weaker */
	CHECK(anchor_tab_select(&t, out) == 4);
	CHECK(out[0] == 1 && out[1] == 2 && out[2] == 3 && out[3] == 5);
}

static void test_spread_all_collinear_kept(void)
{
	struct anchor_tab t;
	uint16_t out[MPOLL_MAX];

	anchor_tab_init(&t);
	for (uint16_t a = 1; a <= 5; a++) {
		put(&t, a, 2, (int32_t)a * 2000, 0, (int16_t)(-600 - 10 * a));
	}
	CHECK(anchor_tab_select(&t, out) == 4);
	CHECK(out[0] == 1 && out[1] == 2 && out[2] == 3 && out[3] == 4);
}

/* The planner (ANCLA abcn_plan.py / abcn_sched.h) gives common anchors a phase
 * 0..ABCN_PHASES-1 and they transmit only in the superframes whose counter is
 * congruent to it: an anchor is silent ABCN_PHASES-1 of every ABCN_PHASES
 * discovery rounds BY DESIGN. */
static void test_phased_anchor_not_evicted(void)
{
	struct anchor_tab t;
	uint16_t out[MPOLL_MAX];

	anchor_tab_init(&t);
	for (int round = 0; round < 40; round++) {
		anchor_tab_round_begin(&t);
		if (round % ANCHOR_TAB_ABCN_PHASES == 1) {   /* phase 1 of 4 */
			hear(&t, 7, -700);
		}
		anchor_tab_round_end(&t);
		CHECK(round < 1 || anchor_tab_select(&t, out) == 1);
	}
}

static void test_silent_anchor_evicted(void)
{
	struct anchor_tab t;
	uint16_t out[MPOLL_MAX];

	CHECK(ANCHOR_TAB_EVICT_ROUNDS == 2 * ANCHOR_TAB_ABCN_PHASES);
	anchor_tab_init(&t);
	hear(&t, 1, -700);
	for (int r = 1; r <= ANCHOR_TAB_EVICT_ROUNDS; r++) {
		anchor_tab_round_begin(&t);
		anchor_tab_round_end(&t);
		/* Still there until the 8th silent round, gone on it. */
		CHECK((anchor_tab_select(&t, out) == 1) == (r < ANCHOR_TAB_EVICT_ROUNDS));
	}
	CHECK(anchor_tab_select(&t, out) == 0);
}

static void test_four_phased_anchors_all_present(void)
{
	struct anchor_tab t;
	uint16_t out[MPOLL_MAX];

	anchor_tab_init(&t);
	for (int round = 0; round < 8; round++) {
		anchor_tab_round_begin(&t);
		/* One anchor per round: phases 0..3, spread out so the 4-set passes the
		 * spread rule (corners of a 4 m square). */
		int ph = round % ANCHOR_TAB_ABCN_PHASES;
		int32_t x = (ph & 1) ? 4000 : 0, y = (ph & 2) ? 4000 : 0;

		anchor_tab_heard(&t, (uint16_t)(1 + ph), 1, 0u, x, y, 0, (int16_t)(-700 - 10 * ph));
		anchor_tab_round_end(&t);
	}
	CHECK(anchor_tab_select(&t, out) == 4);
}


/* Plan 4 Task 12 (R10): the ABCN slot of each anchor, from its tx_offset. */
#define HI32(uus) ((uint32_t)(uus) * 256u)   /* ANCLA LOCAL_UUS_TO_HI32 */

static void test_layout_copies(void)
{
	/* Literal ANCLA values (abcn_sched.h at plan 4); tests/abcn_pin checks
	 * them against the ANCLA header itself. */
	CHECK(SF_ABCN_RM0_UUS == 2000u && SF_ABCN_SLOT_UUS == 1220u);
	CHECK(SF_ABCN_N_SLOTS == 16u && SF_ABCN_GDL_SLOT == 16u);
	CHECK(SF_ABCN_REGION_END_UUS == 22740u);
	CHECK(SF_T_ABCN_MS == 24u);
	CHECK(SF_ABCN_UUS_TO_HI32(SF_ABCN_RM0_UUS) == HI32(2000));
}

static void test_slot_from_offset(void)
{
	struct anchor_tab t;

	anchor_tab_init(&t);
	for (int sl = 0; sl < (int)SF_ABCN_N_SLOTS; sl++) {
		anchor_tab_heard(&t, 1, 1, HI32(2000 + sl * 1220), 0, 0, 0, -700);
		CHECK(t.e[0].abcn_slot == sl);
	}
	anchor_tab_heard(&t, 1, 1, HI32(2000 + 3 * 1220) + 1u, 0, 0, 0, -700);   /* off grid */
	CHECK(t.e[0].abcn_slot == -1);
	anchor_tab_heard(&t, 1, 1, HI32(1999), 0, 0, 0, -700);                  /* before slot 0 */
	CHECK(t.e[0].abcn_slot == -1);
	anchor_tab_heard(&t, 1, 1, HI32(2000 + 16 * 1220), 0, 0, 0, -700);       /* GDL: not an anchor slot */
	CHECK(t.e[0].abcn_slot == -1);
	anchor_tab_heard(&t, 1, 1, 0u, 0, 0, 0, -700);
	CHECK(t.e[0].abcn_slot == -1);
}

static void test_best_slot(void)
{
	struct anchor_tab t;
	uint8_t slot = 0xAA;

	anchor_tab_init(&t);
	CHECK(!anchor_tab_best_slot(&t, &slot) && slot == 0xAA);    /* none */
	anchor_tab_heard(&t, 1, 1, HI32(2000 + 4 * 1220), 0, 0, 0, -800);
	anchor_tab_heard(&t, 2, 2, HI32(2000 + 9 * 1220), 0, 0, 0, -650);
	anchor_tab_heard(&t, 3, 1, 12345u, 0, 0, 0, -600);             /* strongest, slot unknown */
	CHECK(anchor_tab_best_slot(&t, &slot) && slot == 9);
	anchor_tab_heard(&t, 1, 1, HI32(2000 + 4 * 1220), 0, 0, 0, -400);
	anchor_tab_heard(&t, 1, 1, HI32(2000 + 4 * 1220), 0, 0, 0, -400);
	anchor_tab_heard(&t, 1, 1, HI32(2000 + 4 * 1220), 0, 0, 0, -400);
	CHECK(anchor_tab_best_slot(&t, &slot) && slot == 4);
	CHECK(!anchor_tab_best_slot(&t, NULL));

	/* Only unknown slots: none. */
	anchor_tab_init(&t);
	anchor_tab_heard(&t, 3, 1, 12345u, 0, 0, 0, -600);
	CHECK(!anchor_tab_best_slot(&t, &slot));
}

int main(void)
{

	test_select_order();
	test_ema();
	test_unknown_level();
	test_evict();
	test_full_replace();
	test_phased_anchor_not_evicted();
	test_silent_anchor_evicted();
	test_four_phased_anchors_all_present();
	test_pos();
	test_reporter_lowest_hop();
	test_spread_replaces_weakest();
	test_spread_all_collinear_kept();
	test_layout_copies();
	test_slot_from_offset();
	test_best_slot();
	if (g_fail) {
		printf("anchor_tab: %d FAILED\n", g_fail);
		return 1;
	}
	printf("anchor_tab: ALL TESTS PASSED\n");
	return 0;
}
