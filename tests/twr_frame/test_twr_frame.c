/* Host tests for src/twr_frame.{c,h}: ABCN, downlink elements, proto 7. */
#include <errno.h>
#include <stdio.h>
#include <string.h>

#include "twr_frame.h"
#include "uwb_frame_802_15_4z.h"

static int g_fail;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); g_fail++; } } while (0)

static struct twr_abcn sample(void)
{
	struct twr_abcn a = { .hop = 1, .frame_counter = 0x01020304, .tx_offset_hi32 = 0x0A0B0C0D,
		.cfg_ver = 5, .zone_id = 0, .x_mm = 1000, .y_mm = -2000, .z_mm = 2500,
		.layout = { 16, 4, 32, 2, 0x1234 } };
	return a;
}

static void test_abcn_golden(void)
{
	struct twr_abcn a = sample();
	static const uint8_t want[41] = {
		0x41,0x88,0x00,0xCA,0xDE,0xFF,0xFF,0x34,0x12,0xF1,
		0x07,0x01,0x04,0x03,0x02,0x01,0x0D,0x0C,0x0B,0x0A,0x05,0x00,
		0xE8,0x03,0x00,0x00, 0x30,0xF8,0xFF,0xFF, 0xC4,0x09,0x00,0x00,
		0x10,0x04,0x20,0x02,0x34,0x12,0x00 };
	uint8_t buf[TWR_ABCN_MAX_LEN];
	CHECK(twr_abcn_build(buf, sizeof buf, 0x1234, &a, NULL, 0) == 41);
	CHECK(memcmp(buf, want, 41) == 0);
}

static void test_abcn_roundtrip_with_dl(void)
{
	struct twr_abcn a = sample(), b;
	uint8_t dl[64], buf[TWR_ABCN_MAX_LEN];
	struct twr_dl_grant g = { {1,2,3,4,5,6,7,8}, 0x0105, { 3, 0xFF, 7, 20 }, 50 };
	uint8_t gp[18];
	CHECK(twr_dl_grant_put(gp, &g) == 18);
	struct twr_dl_elem e1 = { TWR_DL_GRANT, 0x0105, 2, { 2, 7 }, 18, gp };
	uint8_t ap[10];
	struct twr_dl_assign as = { 2, 0x0003, 4, 1, 100, 200, 5 };
	CHECK(twr_dl_assign_put(ap, &as) == 10);
	struct twr_dl_elem e2 = { TWR_DL_ASSIGN, 0x0004, 0, { 0 }, 10, ap };
	int n1 = twr_dl_put(dl, sizeof dl, &e1);
	CHECK(n1 == 5 + 4 + 18);
	int n2 = twr_dl_put(dl + n1, sizeof dl - n1, &e2);
	CHECK(n2 == 5 + 10);
	CHECK(twr_abcn_build(buf, sizeof buf, 0x1234, &a, dl, (uint8_t)(n1 + n2)) == 41 + n1 + n2);

	uint16_t src = 0; const uint8_t *p = NULL; uint8_t pl = 0;
	CHECK(twr_abcn_parse(buf, 41 + n1 + n2, &src, &b, &p, &pl) == 0);
	CHECK(src == 0x1234 && b.hop == 1 && b.frame_counter == a.frame_counter);
	CHECK(b.tx_offset_hi32 == a.tx_offset_hi32 && b.cfg_ver == 5 && b.zone_id == 0);
	CHECK(b.x_mm == 1000 && b.y_mm == -2000 && b.z_mm == 2500);
	CHECK(b.layout.n_abcn_slots == 16 && b.layout.abcn_phases == 4 &&
	      b.layout.n_tag_slots == 32 && b.layout.up_levels == 2 &&
	      b.layout.up_region_uus == 0x1234);
	CHECK(p == buf + 41 && pl == n1 + n2);
}

static void test_abcn_rejects(void)
{
	struct twr_abcn a = sample(), b;
	uint8_t buf[TWR_ABCN_MAX_LEN + 8], dl[100];
	uint16_t src; const uint8_t *p; uint8_t pl;
	memset(dl, 0xAA, sizeof dl);
	CHECK(twr_abcn_build(buf, sizeof buf, 1, &a, dl, 10) == 51);
	CHECK(twr_abcn_parse(buf, 50, &src, &b, &p, &pl) == -EBADMSG);   /* dl past end */
	CHECK(twr_abcn_parse(buf, 51, &src, &b, &p, &pl) == 0);
	CHECK(twr_abcn_parse(buf, 40, &src, &b, &p, &pl) == -EBADMSG);   /* short */
	CHECK(twr_abcn_parse(buf, 0, &src, &b, &p, &pl) == -EBADMSG);
	uint8_t t[60];
	memcpy(t, buf, 51); t[9] = 0xF0;
	CHECK(twr_abcn_parse(t, 51, &src, &b, &p, &pl) == -EBADMSG);     /* type */
	memcpy(t, buf, 51); t[10] = 6;
	CHECK(twr_abcn_parse(t, 51, &src, &b, &p, &pl) == -EBADMSG);     /* proto */
	memcpy(t, buf, 51); t[11] = 4;
	CHECK(twr_abcn_parse(t, 51, &src, &b, &p, &pl) == -EBADMSG);     /* hop */
	memcpy(t, buf, 51); t[5] = 0x01;
	CHECK(twr_abcn_parse(t, 51, &src, &b, &p, &pl) == -EBADMSG);     /* dest not bcast */
	/* failed parse leaves outputs untouched */
	src = 0x7777; b.cfg_ver = 99;
	CHECK(twr_abcn_parse(buf, 50, &src, &b, &p, &pl) == -EBADMSG && src == 0x7777 && b.cfg_ver == 99);
	/* build errors */
	a.hop = 4;
	CHECK(twr_abcn_build(buf, sizeof buf, 1, &a, NULL, 0) == -EINVAL);
	a.hop = 3;
	CHECK(twr_abcn_build(buf, sizeof buf, 1, &a, dl, 85) == -EMSGSIZE);   /* 126 > 125 */
	CHECK(twr_abcn_build(buf, sizeof buf, 1, &a, dl, 84) == 125);
	CHECK(twr_abcn_build(buf, 40, 1, &a, NULL, 0) == -EMSGSIZE);          /* cap */
	CHECK(twr_abcn_build(buf, sizeof buf, 1, &a, NULL, 3) == -EINVAL);
	CHECK(twr_abcn_build(NULL, 100, 1, &a, NULL, 0) == -EINVAL);
}

static void test_dl_elem_roundtrip(void)
{
	uint8_t pay[18], buf[64];
	for (int i = 0; i < 18; i++) pay[i] = (uint8_t)(0x10 + i);
	struct twr_dl_elem e = { TWR_DL_GRANT, 0x0105, 2, { 0x0002, 0x0007 }, 18, pay };
	int n = twr_dl_put(buf, sizeof buf, &e);
	CHECK(n == 27);
	CHECK(buf[0] == 1 && buf[1] == 0x05 && buf[2] == 0x01 && buf[3] == 2 &&
	      buf[4] == 0x02 && buf[5] == 0x00 && buf[6] == 0x07 && buf[7] == 0x00 && buf[8] == 18);
	size_t off = 0; struct twr_dl_elem o;
	CHECK(twr_dl_next(buf, n, &off, &o) == 1);
	CHECK(o.type == TWR_DL_GRANT && o.dest == 0x0105 && o.path_n == 2 &&
	      o.path[0] == 2 && o.path[1] == 7 && o.len == 18 && o.payload == buf + 9);
	CHECK(memcmp(o.payload, pay, 18) == 0);
	CHECK(off == (size_t)n);
	CHECK(twr_dl_next(buf, n, &off, &o) == 0);
	CHECK(twr_dl_put(buf, 26, &e) == -EMSGSIZE);
	/* zero-length payload with NULL pointer is fine */
	struct twr_dl_elem z = { TWR_DL_CMD, 9, 0, { 0 }, 0, NULL };
	CHECK(twr_dl_put(buf, sizeof buf, &z) == 5);
}

static void test_dl_path_limits(void)
{
	uint8_t buf[64], pay[2] = { 1, 2 };
	struct twr_dl_elem e = { TWR_DL_CMD, 1, 4, { 1, 2, 3 }, 2, pay };
	CHECK(twr_dl_put(buf, sizeof buf, &e) == -EINVAL);
	e.path_n = 3;
	CHECK(twr_dl_put(buf, sizeof buf, &e) == 5 + 6 + 2);
	size_t off = 0; struct twr_dl_elem o;
	CHECK(twr_dl_next(buf, 13, &off, &o) == 1);
	CHECK(o.path_n == 3 && o.path[0] == 1 && o.path[1] == 2 && o.path[2] == 3);
	/* hand-built path_n 4 */
	uint8_t bad[] = { 3, 1, 0, 4, 1,0,2,0,3,0,4,0, 0 };
	off = 0;
	CHECK(twr_dl_next(bad, sizeof bad, &off, &o) == -EBADMSG && off == 0);
	/* len past buffer */
	uint8_t over[] = { 3, 1, 0, 0, 5, 1, 2 };
	off = 0;
	CHECK(twr_dl_next(over, sizeof over, &off, &o) == -EBADMSG);
	/* truncated header and truncated path */
	off = 0; CHECK(twr_dl_next(over, 3, &off, &o) == -EBADMSG);
	uint8_t tp[] = { 3, 1, 0, 2, 1, 0 };
	off = 0; CHECK(twr_dl_next(tp, sizeof tp, &off, &o) == -EBADMSG);
	uint8_t nolen[] = { 3, 1, 0, 0 };
	off = 0; CHECK(twr_dl_next(nolen, sizeof nolen, &off, &o) == -EBADMSG);
	off = 99; CHECK(twr_dl_next(over, sizeof over, &off, &o) == -EBADMSG);
}

static void test_dl_for_relay(void)
{
	struct twr_dl_elem e = { TWR_DL_CMD, 1, 2, { 0x000A, 0x000B }, 0, NULL };
	CHECK(twr_dl_for_relay(&e, 1, 0x000A));
	CHECK(twr_dl_for_relay(&e, 2, 0x000B));
	CHECK(!twr_dl_for_relay(&e, 1, 0x000B));
	CHECK(!twr_dl_for_relay(&e, 3, 0x000B));
	CHECK(!twr_dl_for_relay(&e, 0, 0x000A));
	e.path_n = 0;
	CHECK(!twr_dl_for_relay(&e, 1, 0x000A));
	CHECK(!twr_dl_for_relay(NULL, 1, 1));
}

static void test_dl_payloads(void)
{
	uint8_t b[18];
	struct twr_dl_grant g = { {0xE1,0xE2,0xE3,0xE4,0xE5,0xE6,0xE7,0xE8}, 0x0105,
				  { 3, 0xFF, 0x0102, 20 }, 0x0033 }, g2;
	CHECK(twr_dl_grant_put(b, &g) == 18);
	CHECK(b[8] == 0x05 && b[9] == 0x01 && b[10] == 3 && b[11] == 0xFF && b[12] == 2 &&
	      b[13] == 1 && b[14] == 20 && b[15] == 0 && b[16] == 0x33 && b[17] == 0);
	CHECK(twr_dl_grant_get(b, 18, &g2) == 0 && memcmp(&g, &g2, sizeof g) == 0);
	CHECK(twr_dl_grant_get(b, 17, &g2) == -EBADMSG);

	struct twr_dl_config c = { 5, 100, { 1, 2, 3, 4 }, 2, 9, 77 }, c2;
	CHECK(twr_dl_config_put(b, &c) == 13);
	CHECK(twr_dl_config_get(b, 13, &c2) == 0);
	CHECK(c2.moving_p == 5 && c2.static_p == 100 && c2.r.slot_a == 1 && c2.r.slot_b == 2 && c2.r.phase == 3 && c2.r.period_sf == 4 && c2.action == 2 && c2.arg == 9 && c2.act_seq == 77);
	CHECK(twr_dl_config_get(b, 12, &c2) == -EBADMSG);
	c.moving_p = 0;    CHECK(twr_dl_config_put(b, &c) == -EINVAL);
	c.moving_p = 5; c.static_p = 3001; CHECK(twr_dl_config_put(b, &c) == -EINVAL);
	c.static_p = 3000; CHECK(twr_dl_config_put(b, &c) == 13);
	c.moving_p = 101; c.static_p = 100; CHECK(twr_dl_config_put(b, &c) == -EINVAL);
	c.moving_p = c.static_p = 1; CHECK(twr_dl_config_put(b, &c) == 13);
	/* get rejects invalid periods on the wire */
	b[0] = 0; b[1] = 0;
	CHECK(twr_dl_config_get(b, 13, &c2) == -EBADMSG);

	struct twr_dl_assign a = { 2, 0x0003, 4, 1, 100, 200, 5 }, a2;
	CHECK(twr_dl_assign_put(b, &a) == 10);
	CHECK(twr_dl_assign_get(b, 10, &a2) == 0);
	CHECK(a2.hop == 2 && a2.parent == 3 && a2.abcn_slot == 4 && a2.abcn_phase == 1 && a2.up_off_uus == 100 && a2.up_len_uus == 200 && a2.cfg_ver == 5);
	CHECK(twr_dl_assign_get(b, 9, &a2) == -EBADMSG);
}

static void test_proto_ver(void)
{
	CHECK(TWR_PROTO_VER == 7 && UWB_PROTO_VER == 7);
}

static void test_resp_golden(void)
{
	static const uint8_t want[20] = { 0x41,0x88,0x00,0xCA,0xDE,0x00,0x02,0x01,0x01,0xF4,
		0x44,0x33,0x22,0x11, 0x88,0x77,0x66,0x55, 0x02,0x01 };
	uint8_t b[32];
	CHECK(twr_resp_build(b, sizeof b, 0x0101, 0x0200, 0x11223344, 0x55667788, 0x0102) == 20);
	CHECK(memcmp(b, want, 20) == 0);
	uint16_t s, d, q; uint32_t p, r;
	CHECK(twr_resp_parse(b, 20, &s, &d, &p, &r, &q) == 0);
	CHECK(s == 0x0101 && d == 0x0200 && p == 0x11223344 && r == 0x55667788 && q == 0x0102);
}

static void test_resp_parse_rejects(void)
{
	uint8_t b[32];
	uint16_t s = 7, d = 7, q = 7; uint32_t p = 7, r = 7;
	CHECK(twr_resp_build(b, 19, 1, 2, 3, 4, 5) == -EMSGSIZE);
	CHECK(twr_resp_build(NULL, 32, 1, 2, 3, 4, 5) == -EINVAL);
	CHECK(twr_resp_build(b, sizeof b, 1, 2, 3, 4, 5) == 20);
	CHECK(twr_resp_parse(b, 19, &s, &d, &p, &r, &q) == -EBADMSG);
	CHECK(s == 7 && d == 7 && p == 7 && r == 7 && q == 7);
	b[9] = 0xE4;
	CHECK(twr_resp_parse(b, 20, &s, &d, &p, &r, &q) == -EBADMSG);
	b[9] = 0xF4; b[0] = 0x40;
	CHECK(twr_resp_parse(b, 20, &s, &d, &p, &r, &q) == -EBADMSG);
	b[0] = 0x41; b[1] = 0x89;
	CHECK(twr_resp_parse(b, 20, &s, &d, &p, &r, &q) == -EBADMSG);
}

static void test_pos_fix_roundtrip(void)
{
	struct twr_pos p, o;
	uint8_t b[64];
	uint16_t s, d;
	memset(&p, 0, sizeof p);
	p.fix_cnt = 0x0A0B;
	p.u.fix.x_mm = -1; p.u.fix.y_mm = 123456; p.u.fix.res_mm = 42;
	p.batt = 77; p.flags = TWR_POS_F_MOVING;
	p.anchors[0] = 2; p.anchors[1] = 7; p.anchors[2] = 9; p.anchors[3] = 11;
	p.moving_p = 2; p.static_p = 50; p.act_seq = 9;
	CHECK(twr_pos_build(b, sizeof b, 0x0105, 0x0002, &p) == 37);
	CHECK(b[9] == 0xF3 && b[0] == 0x41 && b[1] == 0x88);
	CHECK(b[10] == 0x0B && b[11] == 0x0A);
	CHECK(b[12] == 0xFF && b[13] == 0xFF && b[14] == 0xFF && b[15] == 0xFF);
	CHECK(b[16] == 0x40 && b[17] == 0xE2 && b[18] == 0x01 && b[19] == 0x00);
	CHECK(b[20] == 42 && b[21] == 0);
	CHECK(b[22] == 77 && b[23] == 0x01);
	CHECK(b[24] == 0x02 && b[25] == 0x00);
	CHECK(b[32] == 2 && b[33] == 0 && b[34] == 50 && b[35] == 0 && b[36] == 9);
	CHECK(twr_pos_parse(b, 37, &s, &d, &o) == 0);
	CHECK(s == 0x0105 && d == 0x0002);
	CHECK(o.fix_cnt == p.fix_cnt && o.u.fix.x_mm == -1 && o.u.fix.y_mm == 123456 &&
	      o.u.fix.res_mm == 42 && o.batt == 77 && o.flags == 0x01 &&
	      memcmp(o.anchors, p.anchors, sizeof p.anchors) == 0 &&
	      o.moving_p == 2 && o.static_p == 50 && o.act_seq == 9);
}

static void test_pos_raw_roundtrip(void)
{
	struct twr_pos p, o;
	uint8_t b[64];
	uint16_t s, d;
	memset(&p, 0, sizeof p);
	p.fix_cnt = 3; p.flags = TWR_POS_F_RAW | TWR_POS_F_INFO; p.batt = 0xFF;
	p.u.raw.range_mm[0] = 1000; p.u.raw.range_mm[1] = 2000;
	p.u.raw.range_mm[2] = 3000; p.u.raw.range_mm[3] = 4000;
	p.u.raw.pad = 0xBEEF;   /* must not reach the wire */
	p.anchors[0] = 1; p.anchors[1] = 2; p.anchors[2] = 3; p.anchors[3] = 4;
	p.moving_p = 1; p.static_p = 3000; p.act_seq = 0;
	memset(b, 0x55, sizeof b);
	CHECK(twr_pos_build(b, sizeof b, 0x0100, 0x0001, &p) == 37);
	CHECK(b[12] == 0xE8 && b[13] == 0x03 && b[18] == 0xA0 && b[19] == 0x0F);
	CHECK(b[20] == 0x00 && b[21] == 0x00);
	CHECK(b[23] == 0x0C);
	CHECK(twr_pos_parse(b, 37, &s, &d, &o) == 0);
	CHECK(o.u.raw.pad == 0);
	CHECK(o.u.raw.range_mm[0] == 1000 && o.u.raw.range_mm[1] == 2000 &&
	      o.u.raw.range_mm[2] == 3000 && o.u.raw.range_mm[3] == 4000);
	CHECK(o.flags == (TWR_POS_F_RAW | TWR_POS_F_INFO) && o.batt == 0xFF &&
	      o.moving_p == 1 && o.static_p == 3000);
}

static void test_pos_rejects(void)
{
	struct twr_pos p, o;
	uint8_t b[64];
	uint16_t s = 9, d = 9;
	memset(&p, 0, sizeof p);
	p.moving_p = 2; p.static_p = 50;
	CHECK(twr_pos_build(b, sizeof b, 1, 2, &p) == 37);
	CHECK(twr_pos_build(b, 36, 1, 2, &p) == -EMSGSIZE);
	CHECK(twr_pos_build(NULL, 64, 1, 2, &p) == -EINVAL);
	CHECK(twr_pos_build(b, sizeof b, 1, 2, NULL) == -EINVAL);
	p.moving_p = 60;                       /* moving > static */
	CHECK(twr_pos_build(b, sizeof b, 1, 2, &p) == -EINVAL);
	p.moving_p = 0;
	CHECK(twr_pos_build(b, sizeof b, 1, 2, &p) == -EINVAL);
	p.moving_p = 2; p.static_p = 3001;
	CHECK(twr_pos_build(b, sizeof b, 1, 2, &p) == -EINVAL);
	p.static_p = 50;
	CHECK(twr_pos_build(b, sizeof b, 1, 2, &p) == 37);
	CHECK(twr_pos_parse(b, 36, &s, &d, &o) == -EBADMSG);
	CHECK(s == 9 && d == 9);
	b[9] = 0xEA;
	CHECK(twr_pos_parse(b, 37, &s, &d, &o) == -EBADMSG);
	b[9] = 0xF3;
	b[32] = 60; b[33] = 0;                 /* moving_p 60 > static_p 50 */
	CHECK(twr_pos_parse(b, 37, &s, &d, &o) == -EBADMSG);
	b[32] = 0;
	CHECK(twr_pos_parse(b, 37, &s, &d, &o) == -EBADMSG);
	CHECK(s == 9 && d == 9);
}


/* ---- aggregated uplink and records ---- */

static struct twr_pos pos_sample(void)
{
	struct twr_pos p;
	memset(&p, 0, sizeof p);
	p.fix_cnt = 0x0102; p.u.fix.x_mm = 1000; p.u.fix.y_mm = -2000; p.u.fix.res_mm = 33;
	p.batt = 77; p.flags = TWR_POS_F_MOVING; p.act_seq = 9;
	p.anchors[0] = 0x0011; p.anchors[1] = 0x0022; p.anchors[2] = 0x0033; p.anchors[3] = 0x0044;
	p.moving_p = 2; p.static_p = 50;
	return p;
}

static void test_agg_build_parse(void)
{
	uint8_t b[64]; uint8_t rec[TWR_REC_POS_LEN];
	struct twr_pos p = pos_sample();
	CHECK(twr_rec_pos_put(rec, 0xABCD, &p) == TWR_REC_POS_LEN);
	size_t len = (size_t)twr_agg_begin(b, sizeof b, 7, 2, 2, 5);
	CHECK(len == TWR_AGG_HDR_LEN);
	CHECK(b[0] == 0x41 && b[1] == 0x88 && b[3] == 0xCA && b[4] == 0xDE);
	CHECK(b[5] == 2 && b[6] == 0 && b[7] == 7 && b[8] == 0 && b[9] == 0xF2);
	CHECK(b[10] == 2 && b[11] == 5 && b[12] == 0);
	CHECK(twr_agg_add(b, sizeof b, &len, TWR_REC_POS, rec, TWR_REC_POS_LEN) == 0);
	const uint8_t st[5] = {1, 2, 3, 4, 5};
	CHECK(twr_agg_add(b, sizeof b, &len, TWR_REC_STATUS, st, 5) == 0);
	CHECK(len == 13 + 2 + 15 + 2 + 5 && b[12] == 2);
	CHECK(b[13] == 1 && b[14] == 15 && b[13 + 17] == 5 && b[13 + 18] == 5);

	uint16_t s, d; uint8_t hop, zone, n;
	CHECK(twr_agg_parse_hdr(b, len, &s, &d, &hop, &zone, &n) == 0);
	CHECK(s == 7 && d == 2 && hop == 2 && zone == 5 && n == 2);
	size_t off = TWR_AGG_HDR_LEN;      /* documented form: start at the header length */
	uint8_t type, plen; const uint8_t *pl;
	CHECK(twr_agg_next(b, len, &off, &type, &pl, &plen) == 1);
	CHECK(type == TWR_REC_POS && plen == 15 && pl == b + 15);
	uint16_t tag; struct twr_pos q;
	CHECK(twr_rec_pos_get(pl, plen, &tag, &q) == 0 && tag == 0xABCD);
	CHECK(q.fix_cnt == 0x0102 && q.u.fix.x_mm == 1000 && q.u.fix.y_mm == -2000);
	CHECK(q.u.fix.res_mm == 33 && q.batt == 77 && q.flags == TWR_POS_F_MOVING && q.act_seq == 9);
	CHECK(twr_agg_next(b, len, &off, &type, &pl, &plen) == 1);
	CHECK(type == TWR_REC_STATUS && plen == 5 && memcmp(pl, st, 5) == 0);
	size_t end = off;
	CHECK(end == len);
	CHECK(twr_agg_next(b, len, &off, &type, &pl, &plen) == 0 && off == end);
	off = 0;                           /* 0 also means "from the first record" */
	CHECK(twr_agg_next(b, len, &off, &type, &pl, &plen) == 1 && type == TWR_REC_POS);
}

static void test_agg_add_full(void)
{
	uint8_t b[21]; size_t len = (size_t)twr_agg_begin(b, sizeof b, 7, 2, 1, 0);
	uint8_t pl[15] = {0};
	CHECK(twr_agg_add(b, sizeof b, &len, TWR_REC_POS, pl, 15) == -EMSGSIZE);
	CHECK(len == TWR_AGG_HDR_LEN && b[12] == 0);
	CHECK(twr_agg_add(b, sizeof b, &len, TWR_REC_POS, pl, 6) == 0);   /* 13 + 8 == 21 fits exactly */
	CHECK(len == 21 && b[12] == 1);
	CHECK(twr_agg_add(b, sizeof b, &len, TWR_REC_KA, NULL, 0) == -EMSGSIZE);
	CHECK(len == 21 && b[12] == 1);
	CHECK(twr_agg_add(b, sizeof b, &len, TWR_REC_KA, NULL, 1) == -EINVAL);
	CHECK(twr_agg_add(NULL, sizeof b, &len, TWR_REC_KA, NULL, 0) == -EINVAL);
	/* cap beyond TWR_AGG_MAX_LEN is clamped */
	static uint8_t big[2000]; uint8_t rec[200] = {0};
	size_t bl = (size_t)twr_agg_begin(big, sizeof big, 1, 0, 0, 0);
	int added = 0;
	while (twr_agg_add(big, sizeof big, &bl, TWR_REC_STATUS, rec, 200) == 0) { added++; }
	CHECK(added == 4 && bl == 13 + 4 * 202 && bl <= TWR_AGG_MAX_LEN && big[12] == 4);
	/* n_rec saturation */
	uint8_t c[600]; size_t cl = (size_t)twr_agg_begin(c, sizeof c, 1, 0, 0, 0);
	for (int i = 0; i < 255; i++) { CHECK(twr_agg_add(c, sizeof c, &cl, TWR_REC_KA, NULL, 0) == 0); }
	CHECK(c[12] == 255);
	size_t before = cl;
	CHECK(twr_agg_add(c, sizeof c, &cl, TWR_REC_KA, NULL, 0) == -EMSGSIZE);
	CHECK(cl == before && c[12] == 255);
}

static void test_agg_begin_rejects(void)
{
	uint8_t b[13];
	CHECK(twr_agg_begin(b, 13, 1, 2, 3, 0) == 13);
	CHECK(twr_agg_begin(b, 13, 1, 2, 4, 0) == -EINVAL);
	CHECK(twr_agg_begin(NULL, 13, 1, 2, 0, 0) == -EINVAL);
	CHECK(twr_agg_begin(b, 12, 1, 2, 0, 0) == -EMSGSIZE);
	uint16_t s = 9, d = 9; uint8_t hop = 9, z = 9, n = 9;
	uint8_t f[13] = {0x41,0x88,0,0xCA,0xDE,0,0,0,0,0xF2,1,0,0};
	CHECK(twr_agg_parse_hdr(f, 12, &s, &d, &hop, &z, &n) == -EBADMSG);
	f[9] = 0xF3; CHECK(twr_agg_parse_hdr(f, 13, &s, &d, &hop, &z, &n) == -EBADMSG);
	f[9] = 0xF2; f[0] = 0x42; CHECK(twr_agg_parse_hdr(f, 13, &s, &d, &hop, &z, &n) == -EBADMSG);
	f[0] = 0x41; f[10] = 4; CHECK(twr_agg_parse_hdr(f, 13, &s, &d, &hop, &z, &n) == -EBADMSG);
	f[10] = 1;
	CHECK(twr_agg_parse_hdr(f, TWR_AGG_MAX_LEN + 1, &s, &d, &hop, &z, &n) == -EBADMSG);
	CHECK(s == 9 && d == 9 && hop == 9 && z == 9 && n == 9);
}

static void test_agg_next_rejects(void)
{
	uint8_t b[32]; size_t len = (size_t)twr_agg_begin(b, sizeof b, 1, 0, 0, 0);
	const uint8_t pl[4] = {1, 2, 3, 4};
	CHECK(twr_agg_add(b, sizeof b, &len, TWR_REC_STATUS, pl, 4) == 0);
	uint8_t type = 0, plen = 0; const uint8_t *p = NULL;
	size_t off = TWR_AGG_HDR_LEN;
	CHECK(twr_agg_next(b, len - 1, &off, &type, &p, &plen) == -EBADMSG);   /* payload past end */
	CHECK(off == TWR_AGG_HDR_LEN && type == 0 && p == NULL);
	CHECK(twr_agg_next(b, TWR_AGG_HDR_LEN + 1, &off, &type, &p, &plen) == -EBADMSG);  /* truncated header */
	b[14] = 200;
	CHECK(twr_agg_next(b, len, &off, &type, &p, &plen) == -EBADMSG);       /* len points outside */
	CHECK(off == TWR_AGG_HDR_LEN);
	off = len + 1;
	CHECK(twr_agg_next(b, len, &off, &type, &p, &plen) == -EBADMSG);
	CHECK(twr_agg_next(NULL, len, &off, &type, &p, &plen) == -EBADMSG);
}

static void test_rec_pos_sign(void)
{
	uint8_t r[TWR_REC_POS_LEN]; struct twr_pos p = pos_sample(), q; uint16_t tag;
	p.u.fix.x_mm = -1; p.u.fix.y_mm = -8388608;
	CHECK(twr_rec_pos_put(r, 0x1234, &p) == 15);
	CHECK(r[0] == 0x34 && r[1] == 0x12 && r[2] == 0x02 && r[3] == 0x01);
	CHECK(r[4] == 0xFF && r[5] == 0xFF && r[6] == 0xFF);
	CHECK(r[7] == 0x00 && r[8] == 0x00 && r[9] == 0x80);
	CHECK(r[10] == 33 && r[11] == 0 && r[12] == 77 && r[13] == TWR_POS_F_MOVING && r[14] == 9);
	CHECK(twr_rec_pos_get(r, 15, &tag, &q) == 0);
	CHECK(q.u.fix.x_mm == -1 && q.u.fix.y_mm == -8388608);
	p.u.fix.x_mm = 8388607; p.u.fix.y_mm = 0;
	CHECK(twr_rec_pos_put(r, 1, &p) == 15);
	CHECK(r[4] == 0xFF && r[5] == 0xFF && r[6] == 0x7F);
	CHECK(twr_rec_pos_get(r, 15, &tag, &q) == 0 && q.u.fix.x_mm == 8388607 && q.u.fix.y_mm == 0);
	CHECK(twr_rec_pos_get(r, 16, &tag, &q) == 0);   /* longer tolerated */
}

static void test_rec_pos_range(void)
{
	uint8_t r[TWR_REC_POS_LEN]; struct twr_pos p = pos_sample(), q; uint16_t tag;
	p.u.fix.x_mm = 8388608;
	CHECK(twr_rec_pos_put(r, 1, &p) == -ERANGE);
	p.u.fix.x_mm = 0; p.u.fix.y_mm = -8388609;
	CHECK(twr_rec_pos_put(r, 1, &p) == -ERANGE);
	p.u.fix.y_mm = 8388608;
	CHECK(twr_rec_pos_put(r, 1, &p) == -ERANGE);
	p.u.fix.y_mm = 0; p.flags = TWR_POS_F_RAW;
	CHECK(twr_rec_pos_put(r, 1, &p) == -EINVAL);
	CHECK(twr_rec_pos_put(NULL, 1, &p) == -EINVAL);
	CHECK(twr_rec_pos_put(r, 1, NULL) == -EINVAL);
	p = pos_sample();
	CHECK(twr_rec_pos_put(r, 5, &p) == 15);
	q = pos_sample(); q.fix_cnt = 0x7777; tag = 0x5555;
	CHECK(twr_rec_pos_get(r, 14, &tag, &q) == -EBADMSG);
	CHECK(tag == 0x5555 && q.fix_cnt == 0x7777);
	r[13] = TWR_POS_F_RAW;               /* a record cannot carry raw ranges */
	CHECK(twr_rec_pos_get(r, 15, &tag, &q) == -EBADMSG);
	r[13] = 0;                           /* periods in out are left untouched */
	q = pos_sample(); q.moving_p = 11; q.static_p = 22;
	CHECK(twr_rec_pos_get(r, 15, &tag, &q) == 0 && q.moving_p == 11 && q.static_p == 22);
}

static void test_rec_info_roundtrip(void)
{
	uint8_t r[TWR_REC_INFO_LEN]; struct twr_pos p = pos_sample(), q; uint16_t tag;
	p.moving_p = 2; p.static_p = 600;
	CHECK(twr_rec_info_put(r, 0xBEEF, &p) == 14);
	CHECK(r[0] == 0xEF && r[1] == 0xBE && r[2] == 0x11 && r[3] == 0x00 && r[8] == 0x44);
	CHECK(r[10] == 2 && r[11] == 0 && r[12] == 0x58 && r[13] == 0x02);
	memset(&q, 0, sizeof q);
	CHECK(twr_rec_info_get(r, 14, &tag, &q) == 0);
	CHECK(tag == 0xBEEF && q.anchors[0] == 0x11 && q.anchors[1] == 0x22 &&
	      q.anchors[2] == 0x33 && q.anchors[3] == 0x44 && q.moving_p == 2 && q.static_p == 600);
	CHECK(twr_rec_info_get(r, 13, &tag, &q) == -EBADMSG);
	r[10] = 0;                            /* moving_p 0 invalid */
	CHECK(twr_rec_info_get(r, 14, &tag, &q) == -EBADMSG);
	p.moving_p = 60; p.static_p = 50;
	CHECK(twr_rec_info_put(r, 1, &p) == -EINVAL);
	CHECK(twr_rec_info_put(NULL, 1, &p) == -EINVAL);
}

static void fill(uint8_t *f, uint8_t n, uint8_t seed)
{
	for (uint8_t i = 0; i < n; i++) { f[i] = (uint8_t)(seed + i * 7); }
}

static void test_rec_raw_roundtrip(void)
{
	uint8_t f20[20], f34[34], rec[80];
	fill(f20, 20, 3); fill(f34, 34, 9);
	const uint16_t t1[1] = { 0x0102 }, t3[3] = { 0x0A0B, 0x0C0D, 0x0E0F };
	int16_t lvl; uint16_t tr[TWR_REC_RAW_MAX_TRAIL]; uint8_t tn, fl; const uint8_t *fr;

	CHECK(twr_rec_raw_put(rec, sizeof rec, -655, t1, 1, f20, 20) == 3 + 2 + 20);
	CHECK(rec[0] == 0x71 && rec[1] == 0xFD && rec[2] == 1 && rec[3] == 0x02 && rec[4] == 0x01);
	CHECK(twr_rec_raw_get(rec, 25, &lvl, tr, &tn, &fr, &fl) == 0);
	CHECK(lvl == -655 && tn == 1 && tr[0] == 0x0102 && fl == 20 && fr == rec + 5 && memcmp(fr, f20, 20) == 0);

	CHECK(twr_rec_raw_put(rec, sizeof rec, TWR_REC_LVL_NONE, t3, 3, f34, 34) == 3 + 6 + 34);
	CHECK(rec[0] == 0x00 && rec[1] == 0x80);
	CHECK(twr_rec_raw_get(rec, 43, &lvl, tr, &tn, &fr, &fl) == 0);
	CHECK(lvl == TWR_REC_LVL_NONE && tn == 3 && tr[0] == 0x0A0B && tr[1] == 0x0C0D && tr[2] == 0x0E0F);
	CHECK(fl == 34 && memcmp(fr, f34, 34) == 0);

	CHECK(twr_rec_raw_put(rec, 42, 0, t3, 3, f34, 34) == -EMSGSIZE);
	CHECK(twr_rec_raw_put(rec, sizeof rec, 0, t3, 0, f34, 34) == -EINVAL);
	CHECK(twr_rec_raw_put(rec, sizeof rec, 0, t3, 4, f34, 34) == -EINVAL);
	CHECK(twr_rec_raw_put(NULL, sizeof rec, 0, t3, 3, f34, 34) == -EINVAL);
	uint8_t big[300], bigrec[400];
	memset(big, 1, sizeof big);
	CHECK(twr_rec_raw_put(bigrec, sizeof bigrec, 0, t1, 1, big, 251) == -EMSGSIZE);
}

static void test_rec_raw_bad(void)
{
	uint8_t rec[16] = { 0x11, 0x22, 1, 0xAA, 0xBB, 0xCC, 0xDD, 0, 0, 0, 0, 0, 0, 0, 0, 0 };
	int16_t lvl = 123; uint16_t tr[3] = { 7, 8, 9 }; uint8_t tn = 5, fl = 6; const uint8_t *fr = rec;
	CHECK(twr_rec_raw_get(rec, 3, &lvl, tr, &tn, &fr, &fl) == -EBADMSG);     /* plen < 4 */
	rec[2] = 0;
	CHECK(twr_rec_raw_get(rec, 8, &lvl, tr, &tn, &fr, &fl) == -EBADMSG);     /* trail_n 0 */
	rec[2] = 4;
	CHECK(twr_rec_raw_get(rec, 16, &lvl, tr, &tn, &fr, &fl) == -EBADMSG);    /* trail_n 4 */
	rec[2] = 3;
	CHECK(twr_rec_raw_get(rec, 9, &lvl, tr, &tn, &fr, &fl) == -EBADMSG);     /* trail to the end */
	CHECK(twr_rec_raw_get(rec, 8, &lvl, tr, &tn, &fr, &fl) == -EBADMSG);     /* trail past the end */
	rec[2] = 1;
	CHECK(twr_rec_raw_get(rec, 5, &lvl, tr, &tn, &fr, &fl) == -EBADMSG);     /* empty frame */
	CHECK(lvl == 123 && tr[0] == 7 && tr[1] == 8 && tr[2] == 9 && tn == 5 && fl == 6 && fr == rec);
	CHECK(twr_rec_raw_get(rec, 6, &lvl, tr, &tn, &fr, &fl) == 0 && fl == 1);
}

static void test_push_hop(void)
{
	uint8_t f[20], rec[64], plen;
	fill(f, 20, 5);
	const uint16_t a[1] = { 0xAAAA };
	int n = twr_rec_raw_put(rec, sizeof rec, 42, a, 1, f, 20);
	CHECK(n == 25); plen = (uint8_t)n;
	CHECK(twr_rec_raw_push_hop(rec, &plen, sizeof rec, 0xBBBB) == 0);
	CHECK(plen == 27);
	int16_t lvl; uint16_t tr[3]; uint8_t tn, fl; const uint8_t *fr;
	CHECK(twr_rec_raw_get(rec, plen, &lvl, tr, &tn, &fr, &fl) == 0);
	CHECK(lvl == 42 && tn == 2 && tr[0] == 0xAAAA && tr[1] == 0xBBBB && fl == 20 && memcmp(fr, f, 20) == 0);
	CHECK(twr_rec_raw_push_hop(rec, &plen, sizeof rec, 0xCCCC) == 0 && plen == 29);
	uint8_t copy[64]; memcpy(copy, rec, plen);
	CHECK(twr_rec_raw_push_hop(rec, &plen, sizeof rec, 0xDDDD) == -ENOSPC);
	CHECK(plen == 29 && memcmp(copy, rec, 29) == 0);

	plen = (uint8_t)twr_rec_raw_put(rec, sizeof rec, 0, a, 1, f, 20);
	CHECK(twr_rec_raw_push_hop(rec, &plen, 26, 1) == -EMSGSIZE && plen == 25);
	CHECK(twr_rec_raw_push_hop(rec, &plen, 27, 1) == 0 && plen == 27);
	uint8_t bad = 3;
	CHECK(twr_rec_raw_push_hop(rec, &bad, sizeof rec, 1) == -EBADMSG && bad == 3);
}

static void test_trail_to_path(void)
{
	const uint16_t trail[3] = { 0x000C, 0x000B, 0x000A };   /* origin C, hop 3 */
	uint16_t path[TWR_HOP_MAX] = { 9, 9, 9 };
	twr_trail_to_path(trail, 3, path);
	CHECK(path[0] == 0x0A && path[1] == 0x0B && path[2] == 0x0C);
	struct twr_dl_elem e; memset(&e, 0, sizeof e);
	e.type = TWR_DL_GRANT; e.dest = 0x77; e.path_n = 3;
	memcpy(e.path, path, sizeof path);
	CHECK(twr_dl_for_relay(&e, 1, 0x0A) && !twr_dl_for_relay(&e, 1, 0x0B) && !twr_dl_for_relay(&e, 1, 0x0C));
	CHECK(twr_dl_for_relay(&e, 2, 0x0B) && !twr_dl_for_relay(&e, 2, 0x0A));
	CHECK(twr_dl_for_relay(&e, 3, 0x0C) && !twr_dl_for_relay(&e, 3, 0x0B));
	twr_trail_to_path(trail, 1, path);
	CHECK(path[0] == 0x0C && path[1] == 0 && path[2] == 0);
}

static void test_agg_roundtrip_raw(void)
{
	uint8_t b[200], pos[TWR_REC_POS_LEN], j[64], k[64], f1[20], f2[15];
	struct twr_pos p = pos_sample();
	fill(f1, 20, 1); fill(f2, 15, 50);
	const uint16_t t2[2] = { 0x0011, 0x0022 }, t1[1] = { 0x0033 };
	CHECK(twr_rec_pos_put(pos, 0xABCD, &p) == TWR_REC_POS_LEN);
	int jn = twr_rec_raw_put(j, sizeof j, -700, t2, 2, f1, 20);
	int kn = twr_rec_raw_put(k, sizeof k, TWR_REC_LVL_NONE, t1, 1, f2, 15);
	CHECK(jn == 27 && kn == 20);
	size_t len = (size_t)twr_agg_begin(b, sizeof b, 3, 1, 1, 0);
	CHECK(twr_agg_add(b, sizeof b, &len, TWR_REC_POS, pos, TWR_REC_POS_LEN) == 0);
	CHECK(twr_agg_add(b, sizeof b, &len, TWR_REC_JOIN, j, (uint8_t)jn) == 0);
	CHECK(twr_agg_add(b, sizeof b, &len, TWR_REC_KA, k, (uint8_t)kn) == 0);

	uint16_t s, d; uint8_t hop, zone, n;
	CHECK(twr_agg_parse_hdr(b, len, &s, &d, &hop, &zone, &n) == 0 && n == 3);
	size_t off = TWR_AGG_HDR_LEN; uint8_t type, plen; const uint8_t *pl;
	CHECK(twr_agg_next(b, len, &off, &type, &pl, &plen) == 1 && type == TWR_REC_POS);
	CHECK(twr_agg_next(b, len, &off, &type, &pl, &plen) == 1 && type == TWR_REC_JOIN && plen == jn);
	CHECK(memcmp(pl, j, (size_t)jn) == 0);
	int16_t lvl; uint16_t tr[3]; uint8_t tn, fl; const uint8_t *fr;
	CHECK(twr_rec_raw_get(pl, plen, &lvl, tr, &tn, &fr, &fl) == 0);
	CHECK(lvl == -700 && tn == 2 && tr[0] == 0x11 && tr[1] == 0x22 && fl == 20 && memcmp(fr, f1, 20) == 0);
	CHECK(twr_agg_next(b, len, &off, &type, &pl, &plen) == 1 && type == TWR_REC_KA && plen == kn);
	CHECK(twr_rec_raw_get(pl, plen, &lvl, tr, &tn, &fr, &fl) == 0);
	CHECK(lvl == TWR_REC_LVL_NONE && tn == 1 && tr[0] == 0x33 && fl == 15 && memcmp(fr, f2, 15) == 0);
	CHECK(twr_agg_next(b, len, &off, &type, &pl, &plen) == 0 && off == len);
}

int main(void)
{
	test_rec_raw_roundtrip();
	test_rec_raw_bad();
	test_push_hop();
	test_trail_to_path();
	test_agg_roundtrip_raw();
	test_abcn_golden();
	test_abcn_roundtrip_with_dl();
	test_abcn_rejects();
	test_dl_elem_roundtrip();
	test_dl_path_limits();
	test_dl_for_relay();
	test_dl_payloads();
	test_proto_ver();
	test_resp_golden();
	test_resp_parse_rejects();
	test_pos_fix_roundtrip();
	test_pos_raw_roundtrip();
	test_pos_rejects();
	test_agg_build_parse();
	test_agg_add_full();
	test_agg_begin_rejects();
	test_agg_next_rejects();
	test_rec_pos_sign();
	test_rec_pos_range();
	test_rec_info_roundtrip();
	if (g_fail) { printf("twr_frame: %d FAILED\n", g_fail); return 1; }
	printf("twr_frame: ALL TESTS PASSED\n");
	return 0;
}
