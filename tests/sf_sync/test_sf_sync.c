#include <errno.h>
#include <stdio.h>
#include <string.h>

#include "sf_sync.h"
#include "twr_frame.h"
#include "uwb_frame_802_15_4z.h"

static int g_fail;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); g_fail++; } } while (0)

/* Offset arithmetic only (any hi32 value works): the plan-3 layout, ABCN_RM0_UUS 2000,
 * ABCN_SLOT_UUS 930, UUS_TO_HI32(x) = x*256. Slot 15: 2000 + 15*930 = 15950 uus. */
#define SLOT15_HI32 4083200u

static struct twr_abcn mk(uint8_t hop, uint32_t off)
{
	struct twr_abcn a;

	memset(&a, 0, sizeof a);
	a.hop = hop;
	a.frame_counter = 777;
	a.tx_offset_hi32 = off;
	a.layout.n_abcn_slots = 16;
	a.layout.abcn_phases = 4;
	return a;
}

static void test_offset(void)
{
	/* 4083200 * 4.006 ns = 16.3566 ms (the nominal 15950 uus is 16.3590 ms:
	 * the 4.006 vs 4.00641 constant costs ~2.4 us, below the 1 ms budget). */
	CHECK(sf_sync_offset_us(0) == 0);
	CHECK(sf_sync_offset_us(SLOT15_HI32) == 16357u);
	CHECK(sf_sync_offset_us(125) == 1u);   /* 0.5008 us rounds up */
	CHECK(sf_sync_offset_us(124) == 0u);
}

static void test_classify_beacon(void)
{
	uint8_t buf[64];
	uint16_t map[3] = { 1, 2, 3 };
	struct sf_sync_src s = { 9, 9, 9, true };
	uint32_t fc = 0;
	int n = uwb_frame_beacon_build(buf, sizeof buf, 1234, map, 3);

	CHECK(n > 0);
	CHECK(sf_sync_classify(buf, (size_t)n, &s, &fc) == 0);
	CHECK(s.addr == 0 && s.hop == 0 && s.offset_us == 0 && fc == 1234 && !s.is_gdl);
}

static void test_classify_abcn(void)
{
	uint8_t buf[TWR_ABCN_MAX_LEN];
	struct twr_abcn a = mk(2, SLOT15_HI32);
	struct sf_sync_src s;
	uint32_t fc = 0;
	int n = twr_abcn_build(buf, sizeof buf, 0x0003, &a, NULL, 0);

	CHECK(n == 41);
	CHECK(sf_sync_classify(buf, (size_t)n, &s, &fc) == 0);
	CHECK(s.addr == 3 && s.hop == 2 && s.offset_us == 16357u && fc == 777 && !s.is_gdl);

	/* Review focus 5: rx at 100000 ms from slot 15 -> start 16 ms earlier;
	 * a beacon heard at the superframe start gives the same start +-1 ms. */
	CHECK(sf_sync_start_ms(100016u + 0u, &s) == 100000u);
	{
		uint32_t start_abcn = sf_sync_start_ms(100000u + 16357u / 1000u, &s);
		struct sf_sync_src g = { 0, 0, 0, false };
		uint32_t start_gw = sf_sync_start_ms(100000u, &g);
		int32_t d = (int32_t)(start_abcn - start_gw);

		CHECK(d >= -1 && d <= 1);
	}
}

static void test_classify_rejects(void)
{
	uint8_t buf[TWR_ABCN_MAX_LEN];
	struct sf_sync_src s = { 5, 5, 5, false };
	uint32_t fc = 42;
	struct twr_abcn a = mk(0, 0);
	int n = twr_abcn_build(buf, sizeof buf, 1, &a, NULL, 0);

	CHECK(n == 41);
	CHECK(sf_sync_classify(buf, (size_t)n, &s, &fc) == -EBADMSG);   /* hop 0 */
	CHECK(s.addr == 5 && fc == 42);
	a = mk(3, 0);
	n = twr_abcn_build(buf, sizeof buf, 1, &a, NULL, 0);
	CHECK(sf_sync_classify(buf, (size_t)n, &s, &fc) == 0);          /* hop 3 ok */
	buf[10] = 4;                                                     /* hop 4 */
	CHECK(sf_sync_classify(buf, (size_t)n, &s, &fc) == -EBADMSG);
	CHECK(sf_sync_classify(buf, 5, &s, &fc) == -EBADMSG);
	CHECK(sf_sync_classify(NULL, 0, &s, &fc) == -EBADMSG);
}

static void test_better(void)
{
	struct sf_sync_src g = { 0, 0, 0, false }, h1 = { 4, 1, 0, false }, h1b = { 2, 1, 0, false },
			   h2 = { 3, 2, 0, false };

	CHECK(sf_sync_better(&g, -900, &h1, -600));
	CHECK(!sf_sync_better(&h1, -600, &g, -900));
	CHECK(sf_sync_better(&h1, -900, &h2, -600));
	CHECK(sf_sync_better(&h1, -600, &h1b, -700));
	CHECK(!sf_sync_better(&h1, -800, &h1b, -700));
	CHECK(sf_sync_better(&h1b, -700, &h1, -700));   /* lower addr */
	CHECK(!sf_sync_better(&h1, -700, &h1b, -700));
}

/* Plan 4 Task 12: the gateway's GDL frame (a hop-0 ABCN from 0x0000 with a DL
 * block, slot ABCN_GDL_SLOT) is classified only so its DL block can be read:
 * SF_SYNC_GDL, never 0, so no caller can mistake it for a sync frame, and
 * sf_sync_better() never prefers it. */
static void test_classify_gdl(void)
{
	uint8_t buf[TWR_ABCN_MAX_LEN];
	uint8_t dl[5] = { TWR_DL_CMD, 0x01, 0x00, 0, 0 };
	struct twr_abcn a = mk(0, SF_ABCN_UUS_TO_HI32(SF_ABCN_RM0_UUS +
						     SF_ABCN_GDL_SLOT * SF_ABCN_SLOT_UUS));
	struct sf_sync_src s = { 9, 9, 9, false };
	uint32_t fc = 0;
	int n = twr_abcn_build(buf, sizeof buf, TWR_ADDR_GW, &a, dl, sizeof dl);

	CHECK(n == 41 + 5);
	CHECK(sf_sync_classify(buf, (size_t)n, &s, &fc) == SF_SYNC_GDL);
	CHECK(SF_SYNC_GDL > 0);
	CHECK(s.is_gdl && s.addr == 0 && s.hop == 0 && fc == 777);

	/* Without a DL block, or from an anchor address: not a GDL. */
	n = twr_abcn_build(buf, sizeof buf, TWR_ADDR_GW, &a, NULL, 0);
	CHECK(sf_sync_classify(buf, (size_t)n, &s, &fc) == -EBADMSG);
	n = twr_abcn_build(buf, sizeof buf, 0x0003, &a, dl, sizeof dl);
	CHECK(sf_sync_classify(buf, (size_t)n, &s, &fc) == -EBADMSG);
}

static void test_better_never_gdl(void)
{
	struct sf_sync_src gdl = { 0, 0, 0, true }, h3 = { 9, 3, 0, false }, g = { 0, 0, 0, false };

	CHECK(!sf_sync_better(&gdl, 0, &h3, -1000));   /* a GDL never replaces a source */
	CHECK(sf_sync_better(&h3, -1000, &gdl, 0));    /* any real source beats one */
	CHECK(sf_sync_better(&g, -1000, &gdl, 0));
	CHECK(!sf_sync_better(&gdl, 0, &gdl, -100));
}

int main(void)
{
	test_offset();
	test_classify_beacon();
	test_classify_abcn();
	test_classify_rejects();
	test_better();
	test_classify_gdl();
	test_better_never_gdl();
	if (g_fail) {
		printf("sf_sync: %d FAILED\n", g_fail);
		return 1;
	}
	printf("sf_sync: ALL TESTS PASSED\n");
	return 0;
}
