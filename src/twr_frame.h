/*
 * Copyright (c) 2026 Innovaforce
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Protocol 7 frames of the multi-hop TWR MAC: the ABCN anchor beacon (0xF1)
 * and the downlink elements it carries. Pure C, no Zephyr, host-tested in
 * tests/twr_frame/. The anchor repo owns this file; the tag carries a
 * byte-identical copy (same rule as blink_frame.{c,h}).
 *
 * Function codes (checked against both repos): 0xF0 is BLINK, so 0xF1 ABCN,
 * 0xF2 aggregated uplink, 0xF3 POS7, 0xF4 RESP7. All multibyte integers are
 * little-endian. Lengths exclude the FCS.
 */
#ifndef TWR_FRAME_H
#define TWR_FRAME_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define TWR_PROTO_VER        7
#define TWR_FRAME_TYPE_ABCN  0xF1
#define TWR_FRAME_TYPE_AGG   0xF2
#define TWR_FRAME_TYPE_POS   0xF3
#define TWR_FRAME_TYPE_RESP  0xF4
#define TWR_HOP_MAX          3
#define TWR_ADDR_GW          0x0000u
#define TWR_ADDR_BCAST       0xFFFFu
#define TWR_ABCN_FIXED_LEN   41      /* bytes, excl. FCS, before the downlink block */
#define TWR_ABCN_MAX_LEN     125     /* standard 802.15.4 PSDU 127 minus FCS */

struct twr_sf_layout {
	uint8_t  n_abcn_slots;   /* 16 */
	uint8_t  abcn_phases;    /* M = 4 */
	uint8_t  n_tag_slots;
	uint8_t  up_levels;      /* 0..3 */
	uint16_t up_region_uus;
};

struct twr_abcn {
	uint8_t  hop;            /* 0 = gateway */
	uint32_t frame_counter;  /* the gateway's, copied */
	uint32_t tx_offset_hi32; /* TX offset from GW superframe start, 256-DTU units */
	uint8_t  cfg_ver;
	uint8_t  zone_id;        /* 0 in phase 1 */
	int32_t  x_mm, y_mm, z_mm;
	struct twr_sf_layout layout;
};

/* Builder: bytes written, -EINVAL (null pointer, hop > TWR_HOP_MAX, dl NULL
 * with dl_len > 0), -EMSGSIZE (41 + dl_len > TWR_ABCN_MAX_LEN or > cap).
 * Parser: 0 or -EBADMSG (short, wrong header/type/proto, hop > 3, dl_len past
 * len). Outputs are written only on success; *dl points into buf. */
int twr_abcn_build(uint8_t *buf, size_t cap, uint16_t src,
		   const struct twr_abcn *a, const uint8_t *dl, uint8_t dl_len);
int twr_abcn_parse(const uint8_t *buf, size_t len, uint16_t *src,
		   struct twr_abcn *a, const uint8_t **dl, uint8_t *dl_len);

enum twr_dl_type { TWR_DL_GRANT = 1, TWR_DL_CONFIG = 2, TWR_DL_CMD = 3,
		   TWR_DL_ASSIGN = 4, TWR_DL_SURVEY = 5 };

struct twr_dl_elem {
	uint8_t        type;
	uint16_t       dest;                 /* tag or anchor short address */
	uint8_t        path_n;               /* 0..TWR_HOP_MAX relays, top first */
	uint16_t       path[TWR_HOP_MAX];
	uint8_t        len;
	const uint8_t *payload;
};

/* Encoding: type(1) dest(2) path_n(1) path(2*path_n) len(1) payload(len).
 * put: bytes written, -EINVAL (null, path_n > TWR_HOP_MAX, payload NULL with
 * len > 0), -EMSGSIZE. next: 1 element read (*off advanced), 0 at the end,
 * -EBADMSG (path_n > TWR_HOP_MAX or any field past len; e and *off untouched). */
int  twr_dl_put(uint8_t *buf, size_t cap, const struct twr_dl_elem *e);
int  twr_dl_next(const uint8_t *buf, size_t len, size_t *off, struct twr_dl_elem *e);
/* True when this anchor (at my_hop, 1..path_n) is the relay named at
 * path[my_hop-1]. False for my_hop 0, my_hop > path_n, or another address. */
bool twr_dl_for_relay(const struct twr_dl_elem *e, uint8_t my_hop, uint16_t my_addr);

struct twr_resv {            /* deterministic slot reservation (spec 5.9) */
	uint8_t  slot_a;
	uint8_t  slot_b;         /* 0xFF = none; used at 10 Hz */
	uint16_t phase;
	uint16_t period_sf;
};
struct twr_dl_grant  { uint8_t eui[8]; uint16_t short_addr; struct twr_resv r; uint16_t lease_sf; };      /* 18 B */
struct twr_dl_config { uint16_t moving_p, static_p; struct twr_resv r;
		       uint8_t action, arg, act_seq; };                                                    /* 13 B */
struct twr_dl_assign { uint8_t hop; uint16_t parent; uint8_t abcn_slot, abcn_phase;
		       uint16_t up_off_uus, up_len_uus; uint8_t cfg_ver; };                               /* 10 B */

/* put: payload size or -EINVAL (null; config periods outside
 * 1 <= moving_p <= static_p <= 3000, units of 100 ms).
 * get: 0, or -EBADMSG when len is short (a longer payload is tolerated) or,
 * for config, the periods are invalid. Outputs written only on success. */
int twr_dl_grant_put (uint8_t out[18], const struct twr_dl_grant *g);
int twr_dl_grant_get (const uint8_t *p, uint8_t len, struct twr_dl_grant *g);
int twr_dl_config_put(uint8_t out[13], const struct twr_dl_config *c);
int twr_dl_config_get(const uint8_t *p, uint8_t len, struct twr_dl_config *c);
int twr_dl_assign_put(uint8_t out[10], const struct twr_dl_assign *a);
int twr_dl_assign_get(const uint8_t *p, uint8_t len, struct twr_dl_assign *a);


/* ---- RESP7 (0xF4) and POS7 (0xF3) --------------------------------------- */

#define TWR_RESP_LEN 20
#define TWR_POS_LEN  37
#define TWR_POS_F_MOVING 0x01u
#define TWR_POS_F_ALERT  0x02u
#define TWR_POS_F_RAW    0x04u   /* ranges[] carried instead of x/y/res */
#define TWR_POS_F_INFO   0x08u   /* reporter must forward a TAGINFO record */

/* Builder: TWR_RESP_LEN, -EINVAL (null), -EMSGSIZE (cap < 20).
 * Parser: 0 or -EBADMSG (len < 20, bad frame control or type). Outputs are
 * written only on success. */
int twr_resp_build(uint8_t *buf, size_t cap, uint16_t src, uint16_t dest,
		   uint32_t poll_rx_lo32, uint32_t resp_tx_lo32, uint16_t quality);
int twr_resp_parse(const uint8_t *buf, size_t len, uint16_t *src, uint16_t *dest,
		   uint32_t *poll_rx_lo32, uint32_t *resp_tx_lo32, uint16_t *quality);

struct twr_pos {
	uint16_t fix_cnt;
	union {
		struct { int32_t x_mm, y_mm; uint16_t res_mm; } fix;   /* flags & RAW == 0 */
		struct { uint16_t range_mm[4]; uint16_t pad; } raw;    /* flags & RAW != 0 (8 B used, 2 B zero) */
	} u;
	uint8_t  batt;           /* 0..100, 0xFF = no reading (UWB_FRAME_POS_SOC_CONNECTED) */
	uint8_t  flags;
	uint16_t anchors[4];     /* order = multi-poll list; [0] is the reporter */
	uint16_t moving_p, static_p;
	uint8_t  act_seq;
};

/* Builder: TWR_POS_LEN, -EINVAL (null, or periods outside
 * 1 <= moving_p <= static_p <= 3000), -EMSGSIZE. In RAW mode wire bytes
 * [20-21] are zero whatever raw.pad holds. Parser: 0 or -EBADMSG (short, bad
 * header/type, invalid periods); raw.pad is parsed as 0. */
int twr_pos_build(uint8_t *buf, size_t cap, uint16_t src, uint16_t dest, const struct twr_pos *p);
int twr_pos_parse(const uint8_t *buf, size_t len, uint16_t *src, uint16_t *dest, struct twr_pos *p);

/* ---- Aggregated uplink (0xF2) and its records ---------------------------- */

#define TWR_AGG_HDR_LEN   13      /* 10-byte header + hop + zone_id + n_rec */
#define TWR_AGG_MAX_LEN   1021    /* DW3000 extended PHR, 1023 minus FCS; enabled in plan 4 */
#define TWR_REC_POS_LEN   15
#define TWR_REC_INFO_LEN  14
enum twr_rec_type { TWR_REC_POS = 1, TWR_REC_TAGINFO = 2, TWR_REC_JOIN = 3, TWR_REC_ALERT = 4,
		    TWR_REC_STATUS = 5, TWR_REC_ACK = 6, TWR_REC_SURVEY = 7, TWR_REC_KA = 8 };

/* Frame: header(10) hop(1) zone_id(1) n_rec(1) then records; records inherit the
 * reporting anchor's zone (zone_id is 0 in phase 1). Records: type(1) len(1) payload(len).
 * begin: TWR_AGG_HDR_LEN, -EINVAL (null, hop > TWR_HOP_MAX), -EMSGSIZE (cap < 13).
 * add: 0, -EINVAL (null, payload NULL with plen > 0), -EMSGSIZE (the frame would
 * exceed min(cap, TWR_AGG_MAX_LEN), or n_rec is already 255); on error *len and
 * n_rec are unchanged. */
int  twr_agg_begin(uint8_t *buf, size_t cap, uint16_t src, uint16_t dest, uint8_t hop, uint8_t zone_id);
int  twr_agg_add(uint8_t *buf, size_t cap, size_t *len, uint8_t type,
		 const uint8_t *payload, uint8_t plen);
/* parse_hdr: 0 or -EBADMSG (len < 13 or > TWR_AGG_MAX_LEN, bad header/type,
 * hop > 3); outputs written only on success.
 * next: *off is where to read; 0 or TWR_AGG_HDR_LEN both mean "first record".
 * Returns 1 (record read, *off advanced past it), 0 exactly at the end (*off ==
 * len), -EBADMSG (record header or payload past len, or *off > len); on any
 * return but 1 the outputs and *off are untouched. *payload points into buf. */
int  twr_agg_parse_hdr(const uint8_t *buf, size_t len, uint16_t *src, uint16_t *dest,
		       uint8_t *hop, uint8_t *zone_id, uint8_t *n_rec);
int  twr_agg_next(const uint8_t *buf, size_t len, size_t *off,
		  uint8_t *type, const uint8_t **payload, uint8_t *plen);

/* POS record: tag(2) fix_cnt(2) x_mm int24(3) y_mm int24(3) res_mm(2) batt(1)
 * flags(1) act_seq(1). Uses p->fix_cnt, u.fix, batt, flags, act_seq; periods and
 * anchors are not carried and get() leaves them untouched in *out.
 * put: 15, -EINVAL (null, TWR_POS_F_RAW set), -ERANGE (x or y outside
 * [-8388608, 8388607]). get: 0 or -EBADMSG (plen < 15, or RAW set in the wire
 * flags); outputs written only on success. */
int  twr_rec_pos_put(uint8_t out[TWR_REC_POS_LEN], uint16_t tag, const struct twr_pos *p);
int  twr_rec_pos_get(const uint8_t *p, uint8_t plen, uint16_t *tag, struct twr_pos *out);
/* TAGINFO record: tag(2) anchors[4](8) moving_p(2) static_p(2). Uses only
 * anchors, moving_p, static_p. put: 14 or -EINVAL (null, periods outside
 * 1 <= moving_p <= static_p <= 3000). get: 0 or -EBADMSG (plen < 14, invalid
 * periods); other fields of *out are untouched. */
int  twr_rec_info_put(uint8_t out[TWR_REC_INFO_LEN], uint16_t tag, const struct twr_pos *p);
int  twr_rec_info_get(const uint8_t *p, uint8_t plen, uint16_t *tag, struct twr_pos *out);

/* JOIN/KA/ALERT uplink record payload (types TWR_REC_JOIN, TWR_REC_KA, TWR_REC_ALERT):
 * lvl_x10(int16 LE, TWR_REC_LVL_NONE = no reading) trail_n(1, 1..3) trail[trail_n](u16 LE,
 * the anchor that heard the tag first) tag frame without FCS, verbatim.
 * put: bytes written; -EINVAL (null, trail_n 0 or > 3, empty frame); -EMSGSIZE (> cap or > 255).
 * get: 0 or -EBADMSG (plen < 4, trail_n 0 or > 3, trail past plen, empty frame); -EINVAL on a
 * null output; outputs only on success; *frame points into p. push_hop: appends my_addr to the
 * trail (the frame shifts): 0; -EINVAL (null), -EBADMSG (malformed), -ENOSPC (trail already 3),
 * -EMSGSIZE (> cap or > 255); *plen changes only on success. */
#define TWR_REC_RAW_MAX_TRAIL 3
#define TWR_REC_LVL_NONE      ((int16_t)0x8000)
int  twr_rec_raw_put(uint8_t *out, size_t cap, int16_t lvl_x10, const uint16_t *trail, uint8_t trail_n,
		     const uint8_t *frame, uint8_t flen);
int  twr_rec_raw_get(const uint8_t *p, uint8_t plen, int16_t *lvl_x10, uint16_t trail[TWR_REC_RAW_MAX_TRAIL],
		     uint8_t *trail_n, const uint8_t **frame, uint8_t *flen);
int  twr_rec_raw_push_hop(uint8_t *p, uint8_t *plen, size_t cap, uint16_t my_addr);
/* Reverse a trail (origin first) into a downlink path (hop-1 relay first); path_n = trail_n.
 * Entries of path past trail_n are zeroed. */
void twr_trail_to_path(const uint16_t *trail, uint8_t trail_n, uint16_t path[TWR_HOP_MAX]);
/* The GDL downlink frame is an ABCN with hop 0 (no new frame type). */
#define TWR_DL_CONFIG_ACT_NONE 0

#endif /* TWR_FRAME_H */
