/*
 * Copyright (c) 2026 Innovaforce
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Protocol 7 ABCN and downlink elements. See twr_frame.h. Pure C.
 */
#include "twr_frame.h"

#include <errno.h>
#include <string.h>

#define TWR_PERIOD_MAX 3000u

static void put16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static void put32(uint8_t *p, uint32_t v)
{
	p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8);
	p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24);
}
static uint16_t get16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static uint32_t get32(const uint8_t *p)
{
	return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) |
	       ((uint32_t)p[3] << 24);
}

int twr_abcn_build(uint8_t *buf, size_t cap, uint16_t src,
		   const struct twr_abcn *a, const uint8_t *dl, uint8_t dl_len)
{
	if (!buf || !a || (dl_len > 0 && !dl) || a->hop > TWR_HOP_MAX) {
		return -EINVAL;
	}
	size_t total = (size_t)TWR_ABCN_FIXED_LEN + dl_len;
	if (total > TWR_ABCN_MAX_LEN || total > cap) {
		return -EMSGSIZE;
	}
	buf[0] = 0x41; buf[1] = 0x88; buf[2] = 0x00;
	buf[3] = 0xCA; buf[4] = 0xDE;
	put16(&buf[5], TWR_ADDR_BCAST);
	put16(&buf[7], src);
	buf[9] = TWR_FRAME_TYPE_ABCN;
	buf[10] = TWR_PROTO_VER;
	buf[11] = a->hop;
	put32(&buf[12], a->frame_counter);
	put32(&buf[16], a->tx_offset_hi32);
	buf[20] = a->cfg_ver;
	buf[21] = a->zone_id;
	put32(&buf[22], (uint32_t)a->x_mm);
	put32(&buf[26], (uint32_t)a->y_mm);
	put32(&buf[30], (uint32_t)a->z_mm);
	buf[34] = a->layout.n_abcn_slots;
	buf[35] = a->layout.abcn_phases;
	buf[36] = a->layout.n_tag_slots;
	buf[37] = a->layout.up_levels;
	put16(&buf[38], a->layout.up_region_uus);
	buf[40] = dl_len;
	if (dl_len) {
		memcpy(&buf[41], dl, dl_len);
	}
	return (int)total;
}

int twr_abcn_parse(const uint8_t *buf, size_t len, uint16_t *src,
		   struct twr_abcn *a, const uint8_t **dl, uint8_t *dl_len)
{
	if (!buf || !src || !a || !dl || !dl_len || len < TWR_ABCN_FIXED_LEN) {
		return -EBADMSG;
	}
	if (buf[0] != 0x41 || buf[1] != 0x88 || buf[3] != 0xCA || buf[4] != 0xDE ||
	    get16(&buf[5]) != TWR_ADDR_BCAST || buf[9] != TWR_FRAME_TYPE_ABCN ||
	    buf[10] != TWR_PROTO_VER || buf[11] > TWR_HOP_MAX) {
		return -EBADMSG;
	}
	uint8_t n = buf[40];
	if ((size_t)TWR_ABCN_FIXED_LEN + n > len) {
		return -EBADMSG;
	}
	*src = get16(&buf[7]);
	a->hop = buf[11];
	a->frame_counter = get32(&buf[12]);
	a->tx_offset_hi32 = get32(&buf[16]);
	a->cfg_ver = buf[20];
	a->zone_id = buf[21];
	a->x_mm = (int32_t)get32(&buf[22]);
	a->y_mm = (int32_t)get32(&buf[26]);
	a->z_mm = (int32_t)get32(&buf[30]);
	a->layout.n_abcn_slots = buf[34];
	a->layout.abcn_phases = buf[35];
	a->layout.n_tag_slots = buf[36];
	a->layout.up_levels = buf[37];
	a->layout.up_region_uus = get16(&buf[38]);
	*dl = &buf[TWR_ABCN_FIXED_LEN];
	*dl_len = n;
	return 0;
}

int twr_dl_put(uint8_t *buf, size_t cap, const struct twr_dl_elem *e)
{
	if (!buf || !e || e->path_n > TWR_HOP_MAX || (e->len > 0 && !e->payload)) {
		return -EINVAL;
	}
	size_t total = 5u + 2u * e->path_n + e->len;
	if (total > cap) {
		return -EMSGSIZE;
	}
	size_t o = 0;
	buf[o++] = e->type;
	put16(&buf[o], e->dest); o += 2;
	buf[o++] = e->path_n;
	for (unsigned i = 0; i < e->path_n; i++) {
		put16(&buf[o], e->path[i]); o += 2;
	}
	buf[o++] = e->len;
	if (e->len) {
		memcpy(&buf[o], e->payload, e->len);
	}
	return (int)total;
}

int twr_dl_next(const uint8_t *buf, size_t len, size_t *off, struct twr_dl_elem *e)
{
	if (!buf || !off || !e) {
		return -EBADMSG;
	}
	size_t o = *off;
	if (o > len) {
		return -EBADMSG;
	}
	if (o == len) {
		return 0;
	}
	if (len - o < 4) {
		return -EBADMSG;
	}
	uint8_t pn = buf[o + 3];
	if (pn > TWR_HOP_MAX || len - o < 4u + 2u * pn + 1u) {
		return -EBADMSG;
	}
	size_t lo = o + 4u + 2u * pn;
	uint8_t plen = buf[lo];
	if (len - (lo + 1) < plen) {
		return -EBADMSG;
	}
	struct twr_dl_elem t;
	memset(&t, 0, sizeof t);
	t.type = buf[o];
	t.dest = get16(&buf[o + 1]);
	t.path_n = pn;
	for (unsigned i = 0; i < pn; i++) {
		t.path[i] = get16(&buf[o + 4 + 2u * i]);
	}
	t.len = plen;
	t.payload = &buf[lo + 1];
	*e = t;
	*off = lo + 1 + plen;
	return 1;
}

bool twr_dl_for_relay(const struct twr_dl_elem *e, uint8_t my_hop, uint16_t my_addr)
{
	if (!e || my_hop == 0 || my_hop > e->path_n || my_hop > TWR_HOP_MAX) {
		return false;
	}
	return e->path[my_hop - 1] == my_addr;
}

/* ---- payloads ---------------------------------------------------------- */

static void resv_put(uint8_t *p, const struct twr_resv *r)
{
	p[0] = r->slot_a; p[1] = r->slot_b;
	put16(&p[2], r->phase); put16(&p[4], r->period_sf);
}
static void resv_get(const uint8_t *p, struct twr_resv *r)
{
	r->slot_a = p[0]; r->slot_b = p[1];
	r->phase = get16(&p[2]); r->period_sf = get16(&p[4]);
}

int twr_dl_grant_put(uint8_t out[18], const struct twr_dl_grant *g)
{
	if (!out || !g) {
		return -EINVAL;
	}
	memcpy(out, g->eui, 8);
	put16(&out[8], g->short_addr);
	resv_put(&out[10], &g->r);
	put16(&out[16], g->lease_sf);
	return 18;
}

int twr_dl_grant_get(const uint8_t *p, uint8_t len, struct twr_dl_grant *g)
{
	if (!p || !g || len < 18) {
		return -EBADMSG;
	}
	memcpy(g->eui, p, 8);
	g->short_addr = get16(&p[8]);
	resv_get(&p[10], &g->r);
	g->lease_sf = get16(&p[16]);
	return 0;
}

static bool periods_ok(uint16_t mv, uint16_t st)
{
	return mv >= 1 && mv <= st && st <= TWR_PERIOD_MAX;
}

int twr_dl_config_put(uint8_t out[13], const struct twr_dl_config *c)
{
	if (!out || !c || !periods_ok(c->moving_p, c->static_p)) {
		return -EINVAL;
	}
	put16(&out[0], c->moving_p);
	put16(&out[2], c->static_p);
	resv_put(&out[4], &c->r);
	out[10] = c->action; out[11] = c->arg; out[12] = c->act_seq;
	return 13;
}

int twr_dl_config_get(const uint8_t *p, uint8_t len, struct twr_dl_config *c)
{
	if (!p || !c || len < 13) {
		return -EBADMSG;
	}
	uint16_t mv = get16(&p[0]), st = get16(&p[2]);
	if (!periods_ok(mv, st)) {
		return -EBADMSG;
	}
	c->moving_p = mv; c->static_p = st;
	resv_get(&p[4], &c->r);
	c->action = p[10]; c->arg = p[11]; c->act_seq = p[12];
	return 0;
}

int twr_dl_assign_put(uint8_t out[10], const struct twr_dl_assign *a)
{
	if (!out || !a) {
		return -EINVAL;
	}
	out[0] = a->hop;
	put16(&out[1], a->parent);
	out[3] = a->abcn_slot; out[4] = a->abcn_phase;
	put16(&out[5], a->up_off_uus);
	put16(&out[7], a->up_len_uus);
	out[9] = a->cfg_ver;
	return 10;
}

int twr_dl_assign_get(const uint8_t *p, uint8_t len, struct twr_dl_assign *a)
{
	if (!p || !a || len < 10) {
		return -EBADMSG;
	}
	a->hop = p[0];
	a->parent = get16(&p[1]);
	a->abcn_slot = p[3]; a->abcn_phase = p[4];
	a->up_off_uus = get16(&p[5]);
	a->up_len_uus = get16(&p[7]);
	a->cfg_ver = p[9];
	return 0;
}

/* ---- RESP7 and POS7 ---------------------------------------------------- */

static void hdr_put(uint8_t *b, uint16_t dest, uint16_t src, uint8_t type)
{
	b[0] = 0x41; b[1] = 0x88; b[2] = 0x00; b[3] = 0xCA; b[4] = 0xDE;
	put16(&b[5], dest); put16(&b[7], src); b[9] = type;
}

static bool hdr_ok(const uint8_t *b, uint8_t type)
{
	return b[0] == 0x41 && b[1] == 0x88 && b[3] == 0xCA && b[4] == 0xDE &&
	       b[9] == type;
}

int twr_resp_build(uint8_t *buf, size_t cap, uint16_t src, uint16_t dest,
		   uint32_t poll_rx_lo32, uint32_t resp_tx_lo32, uint16_t quality)
{
	if (!buf) {
		return -EINVAL;
	}
	if (cap < TWR_RESP_LEN) {
		return -EMSGSIZE;
	}
	hdr_put(buf, dest, src, TWR_FRAME_TYPE_RESP);
	put32(&buf[10], poll_rx_lo32);
	put32(&buf[14], resp_tx_lo32);
	put16(&buf[18], quality);
	return TWR_RESP_LEN;
}

int twr_resp_parse(const uint8_t *buf, size_t len, uint16_t *src, uint16_t *dest,
		   uint32_t *poll_rx_lo32, uint32_t *resp_tx_lo32, uint16_t *quality)
{
	if (!buf || !src || !dest || !poll_rx_lo32 || !resp_tx_lo32 || !quality ||
	    len < TWR_RESP_LEN || !hdr_ok(buf, TWR_FRAME_TYPE_RESP)) {
		return -EBADMSG;
	}
	*dest = get16(&buf[5]);
	*src = get16(&buf[7]);
	*poll_rx_lo32 = get32(&buf[10]);
	*resp_tx_lo32 = get32(&buf[14]);
	*quality = get16(&buf[18]);
	return 0;
}

int twr_pos_build(uint8_t *buf, size_t cap, uint16_t src, uint16_t dest, const struct twr_pos *p)
{
	if (!buf || !p || !periods_ok(p->moving_p, p->static_p)) {
		return -EINVAL;
	}
	if (cap < TWR_POS_LEN) {
		return -EMSGSIZE;
	}
	hdr_put(buf, dest, src, TWR_FRAME_TYPE_POS);
	put16(&buf[10], p->fix_cnt);
	if (p->flags & TWR_POS_F_RAW) {
		for (unsigned i = 0; i < 4; i++) {
			put16(&buf[12 + 2u * i], p->u.raw.range_mm[i]);
		}
		put16(&buf[20], 0);
	} else {
		put32(&buf[12], (uint32_t)p->u.fix.x_mm);
		put32(&buf[16], (uint32_t)p->u.fix.y_mm);
		put16(&buf[20], p->u.fix.res_mm);
	}
	buf[22] = p->batt;
	buf[23] = p->flags;
	for (unsigned i = 0; i < 4; i++) {
		put16(&buf[24 + 2u * i], p->anchors[i]);
	}
	put16(&buf[32], p->moving_p);
	put16(&buf[34], p->static_p);
	buf[36] = p->act_seq;
	return TWR_POS_LEN;
}

int twr_pos_parse(const uint8_t *buf, size_t len, uint16_t *src, uint16_t *dest, struct twr_pos *p)
{
	if (!buf || !src || !dest || !p || len < TWR_POS_LEN ||
	    !hdr_ok(buf, TWR_FRAME_TYPE_POS)) {
		return -EBADMSG;
	}
	uint16_t mv = get16(&buf[32]), st = get16(&buf[34]);
	if (!periods_ok(mv, st)) {
		return -EBADMSG;
	}
	struct twr_pos t;
	memset(&t, 0, sizeof t);
	t.fix_cnt = get16(&buf[10]);
	t.flags = buf[23];
	if (t.flags & TWR_POS_F_RAW) {
		for (unsigned i = 0; i < 4; i++) {
			t.u.raw.range_mm[i] = get16(&buf[12 + 2u * i]);
		}
	} else {
		t.u.fix.x_mm = (int32_t)get32(&buf[12]);
		t.u.fix.y_mm = (int32_t)get32(&buf[16]);
		t.u.fix.res_mm = get16(&buf[20]);
	}
	t.batt = buf[22];
	for (unsigned i = 0; i < 4; i++) {
		t.anchors[i] = get16(&buf[24 + 2u * i]);
	}
	t.moving_p = mv; t.static_p = st;
	t.act_seq = buf[36];
	*dest = get16(&buf[5]);
	*src = get16(&buf[7]);
	*p = t;
	return 0;
}

/* ---- Aggregated uplink ------------------------------------------------- */

int twr_agg_begin(uint8_t *buf, size_t cap, uint16_t src, uint16_t dest, uint8_t hop,
		   uint8_t zone_id)
{
	if (!buf || hop > TWR_HOP_MAX) {
		return -EINVAL;
	}
	if (cap < TWR_AGG_HDR_LEN) {
		return -EMSGSIZE;
	}
	hdr_put(buf, dest, src, TWR_FRAME_TYPE_AGG);
	buf[10] = hop;
	buf[11] = zone_id;
	buf[12] = 0;
	return TWR_AGG_HDR_LEN;
}

int twr_agg_add(uint8_t *buf, size_t cap, size_t *len, uint8_t type,
		const uint8_t *payload, uint8_t plen)
{
	if (!buf || !len || (plen > 0 && !payload)) {
		return -EINVAL;
	}
	size_t lim = cap < TWR_AGG_MAX_LEN ? cap : TWR_AGG_MAX_LEN;
	size_t l = *len;
	if (l < TWR_AGG_HDR_LEN || buf[12] == 255 || l > lim || lim - l < 2u + plen) {
		return -EMSGSIZE;
	}
	buf[l] = type;
	buf[l + 1] = plen;
	if (plen) {
		memcpy(&buf[l + 2], payload, plen);
	}
	buf[12]++;
	*len = l + 2u + plen;
	return 0;
}

int twr_agg_parse_hdr(const uint8_t *buf, size_t len, uint16_t *src, uint16_t *dest,
		      uint8_t *hop, uint8_t *zone_id, uint8_t *n_rec)
{
	if (!buf || !src || !dest || !hop || !zone_id || !n_rec || len < TWR_AGG_HDR_LEN ||
	    len > TWR_AGG_MAX_LEN || !hdr_ok(buf, TWR_FRAME_TYPE_AGG) ||
	    buf[10] > TWR_HOP_MAX) {
		return -EBADMSG;
	}
	*dest = get16(&buf[5]);
	*src = get16(&buf[7]);
	*hop = buf[10];
	*zone_id = buf[11];
	*n_rec = buf[12];
	return 0;
}

int twr_agg_next(const uint8_t *buf, size_t len, size_t *off,
		 uint8_t *type, const uint8_t **payload, uint8_t *plen)
{
	if (!buf || !off || !type || !payload || !plen || len < TWR_AGG_HDR_LEN) {
		return -EBADMSG;
	}
	size_t o = *off;
	if (o == 0) {
		o = TWR_AGG_HDR_LEN;
	}
	if (o < TWR_AGG_HDR_LEN || o > len) {
		return -EBADMSG;
	}
	if (o == len) {
		return 0;
	}
	if (len - o < 2) {
		return -EBADMSG;
	}
	uint8_t n = buf[o + 1];
	if (len - (o + 2) < n) {
		return -EBADMSG;
	}
	*type = buf[o];
	*payload = &buf[o + 2];
	*plen = n;
	*off = o + 2u + n;
	return 1;
}

#define INT24_MIN_MM (-8388608)
#define INT24_MAX_MM 8388607

static void put24(uint8_t *p, int32_t v)
{
	uint32_t u = (uint32_t)v;
	p[0] = (uint8_t)u; p[1] = (uint8_t)(u >> 8); p[2] = (uint8_t)(u >> 16);
}

static int32_t get24(const uint8_t *p)
{
	uint32_t v = (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16);
	return (v & 0x800000u) ? (int32_t)(v | 0xFF000000u) : (int32_t)v;
}

int twr_rec_pos_put(uint8_t out[TWR_REC_POS_LEN], uint16_t tag, const struct twr_pos *p)
{
	if (!out || !p || (p->flags & TWR_POS_F_RAW)) {
		return -EINVAL;
	}
	if (p->u.fix.x_mm < INT24_MIN_MM || p->u.fix.x_mm > INT24_MAX_MM ||
	    p->u.fix.y_mm < INT24_MIN_MM || p->u.fix.y_mm > INT24_MAX_MM) {
		return -ERANGE;
	}
	put16(&out[0], tag);
	put16(&out[2], p->fix_cnt);
	put24(&out[4], p->u.fix.x_mm);
	put24(&out[7], p->u.fix.y_mm);
	put16(&out[10], p->u.fix.res_mm);
	out[12] = p->batt;
	out[13] = p->flags;
	out[14] = p->act_seq;
	return TWR_REC_POS_LEN;
}

int twr_rec_pos_get(const uint8_t *p, uint8_t plen, uint16_t *tag, struct twr_pos *out)
{
	if (!p || !tag || !out || plen < TWR_REC_POS_LEN || (p[13] & TWR_POS_F_RAW)) {
		return -EBADMSG;
	}
	*tag = get16(&p[0]);
	out->fix_cnt = get16(&p[2]);
	out->u.fix.x_mm = get24(&p[4]);
	out->u.fix.y_mm = get24(&p[7]);
	out->u.fix.res_mm = get16(&p[10]);
	out->batt = p[12];
	out->flags = p[13];
	out->act_seq = p[14];
	return 0;
}

int twr_rec_info_put(uint8_t out[TWR_REC_INFO_LEN], uint16_t tag, const struct twr_pos *p)
{
	if (!out || !p || !periods_ok(p->moving_p, p->static_p)) {
		return -EINVAL;
	}
	put16(&out[0], tag);
	for (unsigned i = 0; i < 4; i++) {
		put16(&out[2 + 2u * i], p->anchors[i]);
	}
	put16(&out[10], p->moving_p);
	put16(&out[12], p->static_p);
	return TWR_REC_INFO_LEN;
}

int twr_rec_info_get(const uint8_t *p, uint8_t plen, uint16_t *tag, struct twr_pos *out)
{
	if (!p || !tag || !out || plen < TWR_REC_INFO_LEN) {
		return -EBADMSG;
	}
	uint16_t mv = get16(&p[10]), st = get16(&p[12]);
	if (!periods_ok(mv, st)) {
		return -EBADMSG;
	}
	*tag = get16(&p[0]);
	for (unsigned i = 0; i < 4; i++) {
		out->anchors[i] = get16(&p[2 + 2u * i]);
	}
	out->moving_p = mv;
	out->static_p = st;
	return 0;
}

/* ---- JOIN/KA/ALERT records with relay trail ------------------------------ */

int twr_rec_raw_put(uint8_t *out, size_t cap, int16_t lvl_x10, const uint16_t *trail, uint8_t trail_n,
		    const uint8_t *frame, uint8_t flen)
{
	if (!out || !trail || !frame || trail_n == 0 || trail_n > TWR_REC_RAW_MAX_TRAIL || flen == 0) {
		return -EINVAL;
	}
	size_t total = 3u + 2u * trail_n + flen;
	if (total > cap || total > 255) {
		return -EMSGSIZE;
	}
	out[0] = (uint8_t)((uint16_t)lvl_x10 & 0xFF);
	out[1] = (uint8_t)(((uint16_t)lvl_x10 >> 8) & 0xFF);
	out[2] = trail_n;
	for (uint8_t i = 0; i < trail_n; i++) {
		out[3 + 2 * i] = (uint8_t)(trail[i] & 0xFF);
		out[4 + 2 * i] = (uint8_t)(trail[i] >> 8);
	}
	memcpy(out + 3 + 2 * trail_n, frame, flen);
	return (int)total;
}

int twr_rec_raw_get(const uint8_t *p, uint8_t plen, int16_t *lvl_x10, uint16_t trail[TWR_REC_RAW_MAX_TRAIL],
		    uint8_t *trail_n, const uint8_t **frame, uint8_t *flen)
{
	if (!p || plen < 4) {
		return -EBADMSG;
	}
	uint8_t n = p[2];
	if (n == 0 || n > TWR_REC_RAW_MAX_TRAIL) {
		return -EBADMSG;
	}
	size_t hdr = 3u + 2u * n;
	if (hdr >= plen) {                 /* trail past the end, or an empty frame */
		return -EBADMSG;
	}
	if (!lvl_x10 || !trail || !trail_n || !frame || !flen) {
		return -EINVAL;
	}
	*lvl_x10 = (int16_t)(uint16_t)(p[0] | (p[1] << 8));
	for (uint8_t i = 0; i < n; i++) {
		trail[i] = (uint16_t)(p[3 + 2 * i] | (p[4 + 2 * i] << 8));
	}
	*trail_n = n;
	*frame = p + hdr;
	*flen = (uint8_t)(plen - hdr);
	return 0;
}

int twr_rec_raw_push_hop(uint8_t *p, uint8_t *plen, size_t cap, uint16_t my_addr)
{
	if (!p || !plen) {
		return -EINVAL;
	}
	if (*plen < 4) {
		return -EBADMSG;
	}
	uint8_t n = p[2];
	if (n == 0 || n > TWR_REC_RAW_MAX_TRAIL || 3u + 2u * n >= *plen) {
		return -EBADMSG;
	}
	if (n == TWR_REC_RAW_MAX_TRAIL) {
		return -ENOSPC;
	}
	if ((size_t)*plen + 2 > cap || (size_t)*plen + 2 > 255) {
		return -EMSGSIZE;
	}
	size_t at = 3u + 2u * n;
	memmove(p + at + 2, p + at, (size_t)*plen - at);
	p[at] = (uint8_t)(my_addr & 0xFF);
	p[at + 1] = (uint8_t)(my_addr >> 8);
	p[2] = (uint8_t)(n + 1);
	*plen = (uint8_t)(*plen + 2);
	return 0;
}

void twr_trail_to_path(const uint16_t *trail, uint8_t trail_n, uint16_t path[TWR_HOP_MAX])
{
	if (!trail || !path) {
		return;
	}
	if (trail_n > TWR_HOP_MAX) {
		trail_n = TWR_HOP_MAX;
	}
	for (uint8_t i = 0; i < TWR_HOP_MAX; i++) {
		path[i] = (i < trail_n) ? trail[trail_n - 1 - i] : 0;
	}
}
