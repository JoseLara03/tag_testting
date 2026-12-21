/* Host test for src/dl_rx.c: what the tag takes from an ABCN/GDL downlink
 * block (plan 4 Task 12). Build: see CLAUDE.md "Host Tests" (dl_rx links
 * src/dl_rx.c src/twr_frame.c). */
#include <errno.h>
#include <stdio.h>
#include <string.h>

#include "dl_rx.h"
#include "twr_frame.h"
#include "uwb_frame_802_15_4z.h"

static int g_fail;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); g_fail++; } } while (0)

static const uint8_t ME[8]    = { 0xDE, 0xAD, 0xBE, 0xEF, 0, 0, 0, 1 };
static const uint8_t OTHER[8] = { 0xDE, 0xAD, 0xBE, 0xEF, 0, 0, 0, 2 };
#define MY_ADDR 0x0107u
#define ABCN_DL_TEST_MAX 48u   /* ANCLA abcn_sched.h ABCN_DL_BUDGET_B: a block that really fits */

/* Append a GRANT for `eui` routed through one relay; returns the new length. */
static size_t put_grant(uint8_t *blk, size_t at, const uint8_t eui[8], uint16_t dest,
			uint16_t sa, uint8_t slot)
{
	uint8_t pay[18];
	struct twr_dl_grant g;
	struct twr_dl_elem e;

	memset(&g, 0, sizeof g);
	memcpy(g.eui, eui, 8);
	g.short_addr = sa;
	g.r.slot_a = slot; g.r.slot_b = 0xFF; g.r.phase = 0; g.r.period_sf = 1;
	g.lease_sf = 75;
	CHECK(twr_dl_grant_put(pay, &g) == 18);
	memset(&e, 0, sizeof e);
	e.type = TWR_DL_GRANT; e.dest = dest; e.path_n = 1; e.path[0] = 0x0003;
	e.len = 18; e.payload = pay;
	int n = twr_dl_put(blk + at, 128 - at, &e);
	CHECK(n > 0);
	return at + (size_t)n;
}

static size_t put_config(uint8_t *blk, size_t at, uint16_t dest, uint16_t mv, uint16_t st)
{
	uint8_t pay[13];
	struct twr_dl_config c;
	struct twr_dl_elem e;

	memset(&c, 0, sizeof c);
	c.moving_p = mv; c.static_p = st;
	c.r.slot_a = 9; c.r.slot_b = 0xFF; c.r.period_sf = 1;
	c.action = 0; c.act_seq = 4;
	CHECK(twr_dl_config_put(pay, &c) == 13);
	memset(&e, 0, sizeof e);
	e.type = TWR_DL_CONFIG; e.dest = dest; e.path_n = 0;
	e.len = 13; e.payload = pay;
	int n = twr_dl_put(blk + at, 128 - at, &e);
	CHECK(n > 0);
	return at + (size_t)n;
}

static void test_grant_only_mine(void)
{
	uint8_t blk[128];
	struct dl_rx_out out[4];
	size_t n = put_grant(blk, 0, OTHER, TWR_ADDR_BCAST, 0x0200, 7);

	n = put_grant(blk, n, ME, TWR_ADDR_BCAST, 0x0107, 9);
	memset(out, 0, sizeof out);
	CHECK(dl_rx_scan(blk, (uint8_t)n, ME, 0, true, out, 4) == 1);
	CHECK(out[0].kind == DL_RX_GRANT);
	CHECK(memcmp(out[0].grant.eui, ME, 8) == 0);
	CHECK(out[0].grant.short_addr == 0x0107 && out[0].grant.r.slot_a == 9);
	CHECK(out[0].grant.lease_sf == 75);
}

static void test_grant_not_wanted(void)
{
	uint8_t blk[128];
	struct dl_rx_out out[2];
	size_t n = put_grant(blk, 0, ME, TWR_ADDR_BCAST, 0x0107, 9);

	CHECK(dl_rx_scan(blk, (uint8_t)n, ME, MY_ADDR, false, out, 2) == 0);
}

static void test_grant_needs_bcast_dest(void)
{
	uint8_t blk[128];
	struct dl_rx_out out[2];
	size_t n = put_grant(blk, 0, ME, MY_ADDR, 0x0107, 9);   /* not BCAST */

	CHECK(dl_rx_scan(blk, (uint8_t)n, ME, 0, true, out, 2) == 0);
}

static void test_config_dest(void)
{
	uint8_t blk[128];
	struct dl_rx_out out[4];
	size_t n = put_config(blk, 0, 0x0999, 2, 50);     /* someone else */

	n = put_config(blk, n, TWR_ADDR_BCAST, 2, 50);     /* BCAST CONFIG: ignored */
	CHECK(dl_rx_scan(blk, (uint8_t)n, ME, MY_ADDR, true, out, 4) == 0);

	n = put_config(blk, n, MY_ADDR, 2, 10);
	memset(out, 0, sizeof out);
	CHECK(dl_rx_scan(blk, (uint8_t)n, ME, MY_ADDR, true, out, 4) == 1);
	CHECK(out[0].kind == DL_RX_CONFIG);
	CHECK(out[0].config.moving_p == 2 && out[0].config.static_p == 10);
	CHECK(out[0].config.act_seq == 4);

	/* Unjoined (my_addr 0): no CONFIG can be ours, even one addressed to 0. */
	n = put_config(blk, 0, 0x0000, 2, 10);
	CHECK(dl_rx_scan(blk, (uint8_t)n, ME, 0, true, out, 4) == 0);
}

static void test_mixed_and_max(void)
{
	uint8_t blk[128];
	struct dl_rx_out out[2];
	size_t n = put_grant(blk, 0, ME, TWR_ADDR_BCAST, 0x0107, 9);

	n = put_config(blk, n, MY_ADDR, 2, 10);
	CHECK(n <= ABCN_DL_TEST_MAX);
	CHECK(dl_rx_scan(blk, (uint8_t)n, ME, MY_ADDR, true, out, 2) == 2);
	CHECK(out[0].kind == DL_RX_GRANT && out[1].kind == DL_RX_CONFIG);
	CHECK(dl_rx_scan(blk, (uint8_t)n, ME, MY_ADDR, true, out, 1) == 1);
	CHECK(out[0].kind == DL_RX_GRANT);
	CHECK(dl_rx_scan(blk, 0, ME, MY_ADDR, true, out, 2) == 0);   /* empty block */
}

static void test_malformed(void)
{
	uint8_t blk[128];
	struct dl_rx_out out[2];
	size_t n = put_grant(blk, 0, ME, TWR_ADDR_BCAST, 0x0107, 9);

	n = put_config(blk, n, MY_ADDR, 2, 10);
	memset(out, 0xAB, sizeof out);
	/* Truncated mid-element: -EBADMSG, out untouched (even the good first one). */
	CHECK(dl_rx_scan(blk, (uint8_t)(n - 3), ME, MY_ADDR, true, out, 2) == -EBADMSG);
	CHECK(((uint8_t *)out)[0] == 0xAB && ((uint8_t *)out)[sizeof out - 1] == 0xAB);
	CHECK(dl_rx_scan(NULL, 4, ME, MY_ADDR, true, out, 2) == -EBADMSG);
	CHECK(dl_rx_scan(blk, (uint8_t)n, NULL, MY_ADDR, true, out, 2) == -EBADMSG);
	CHECK(dl_rx_scan(blk, (uint8_t)n, ME, MY_ADDR, true, NULL, 2) == -EBADMSG);
}

/* A well-framed element whose payload is short or invalid is skipped. */
static void test_bad_payload_skipped(void)
{
	uint8_t blk[128];
	uint8_t pay[13] = { 0 };   /* periods 0/0: invalid CONFIG */
	struct twr_dl_elem e;
	struct dl_rx_out out[2];
	int n;

	memset(&e, 0, sizeof e);
	e.type = TWR_DL_CONFIG; e.dest = MY_ADDR; e.len = 13; e.payload = pay;
	n = twr_dl_put(blk, sizeof blk, &e);
	CHECK(n > 0);
	e.type = TWR_DL_GRANT; e.dest = TWR_ADDR_BCAST; e.len = 10; e.payload = pay;   /* short */
	n += twr_dl_put(blk + n, sizeof blk - (size_t)n, &e);
	CHECK(dl_rx_scan(blk, (uint8_t)n, ME, MY_ADDR, true, out, 2) == 0);
}

static void test_grant_to_event(void)
{
	struct twr_dl_grant g;
	struct uwb_net_event ev;

	memset(&g, 0, sizeof g);
	g.short_addr = 0x0107; g.r.slot_a = 10; g.r.slot_b = 0xFF; g.r.phase = 0;
	g.r.period_sf = 1; g.lease_sf = 75;
	memset(&ev, 0x5A, sizeof ev);
	dl_rx_grant_event(&g, &ev);
	CHECK(ev.kind == UWB_EV_GRANT && ev.relay_grant);
	CHECK(ev.g_short_addr == 0x0107 && ev.g_lease == 75);
	CHECK(ev.resv_slot == 10 && ev.resv_period_sf == 1 && ev.resv_phase == 0);
	CHECK(ev.g_slot == 0 && ev.g_tier == 0 && !ev.alert_pending);
}

static void test_config_to_set(void)
{
	struct twr_dl_config c;
	struct uwb_config_set s;

	memset(&c, 0, sizeof c);
	c.moving_p = 2; c.static_p = 50; c.action = 2; c.arg = 1; c.act_seq = 9;
	CHECK(dl_rx_config_set(&c, &s) == 0);
	CHECK(s.moving_sf == 1 && s.static_sf == 25 && s.action == 2 && s.action_arg == 1 &&
	      s.act_seq == 9 && s.flags == 0);
	c.moving_p = 3; c.static_p = 3;      /* 300 ms rounds up to 2 superframes */
	CHECK(dl_rx_config_set(&c, &s) == 0 && s.moving_sf == 2 && s.static_sf == 2);
	c.moving_p = 2; c.static_p = 52;     /* 26 superframes: past UWB_CFG_SF_MAX */
	s.moving_sf = 77;
	CHECK(dl_rx_config_set(&c, &s) == 0 && s.moving_sf == 1 && s.static_sf == 25);   /* clamped, plan 5 */
	CHECK(dl_rx_config_set(NULL, &s) == -EINVAL);
}

/* Final review I1: a relayed CONFIG becomes UWB_EV_CONFIG with relay_cfg and
 * the reservation it carries (the pinned tag's refresh). */
static void test_config_to_event(void)
{
	struct twr_dl_config c;
	struct uwb_net_event ev;

	memset(&c, 0, sizeof c);
	c.moving_p = 2; c.static_p = 50; c.act_seq = 3;
	c.r.slot_a = 6; c.r.slot_b = 0xFF; c.r.phase = 0; c.r.period_sf = 1;
	memset(&ev, 0x5A, sizeof ev);
	dl_rx_config_event(&c, &ev);
	CHECK(ev.kind == UWB_EV_CONFIG && ev.relay_cfg && !ev.relay_grant);
	CHECK(ev.resv_slot == 6 && ev.resv_period_sf == 1 && ev.resv_phase == 0);
	CHECK(ev.g_short_addr == 0 && !ev.alert_pending);
	dl_rx_config_event(NULL, &ev);   /* no crash, untouched */
	CHECK(ev.resv_slot == 6);
}

int main(void)
{
	test_grant_only_mine();
	test_grant_not_wanted();
	test_grant_needs_bcast_dest();
	test_config_dest();
	test_mixed_and_max();
	test_malformed();
	test_bad_payload_skipped();
	test_grant_to_event();
	test_config_to_set();
	test_config_to_event();
	if (g_fail) {
		printf("dl_rx: %d FAILED\n", g_fail);
		return 1;
	}
	printf("dl_rx: ALL TESTS PASSED\n");
	return 0;
}
