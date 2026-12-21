#include <errno.h>
#include <string.h>

#include "dl_rx.h"

/* Classify one framed element; true and *o filled when it is ours. */
static bool take(const struct twr_dl_elem *e, const uint8_t my_eui[8], uint16_t my_addr,
		 bool want_grant, struct dl_rx_out *o)
{
	if (e->type == TWR_DL_GRANT) {
		if (!want_grant || e->dest != TWR_ADDR_BCAST ||
		    twr_dl_grant_get(e->payload, e->len, &o->grant) != 0 ||
		    memcmp(o->grant.eui, my_eui, 8) != 0) {
			return false;
		}
		o->kind = DL_RX_GRANT;
		return true;
	}
	if (e->type == TWR_DL_CONFIG) {
		if (my_addr == 0u || my_addr == TWR_ADDR_BCAST || e->dest != my_addr ||
		    twr_dl_config_get(e->payload, e->len, &o->config) != 0) {
			return false;
		}
		o->kind = DL_RX_CONFIG;
		return true;
	}
	return false;
}

int dl_rx_scan(const uint8_t *dl, uint8_t dl_len, const uint8_t my_eui[8], uint16_t my_addr,
	       bool want_grant, struct dl_rx_out *out, int max)
{
	struct twr_dl_elem e;
	size_t off = 0;
	int rc;
	int n = 0;

	if ((dl == NULL && dl_len != 0u) || my_eui == NULL || out == NULL) {
		return -EBADMSG;
	}
	if (dl_len == 0u) {
		return 0;   /* an ABCN without a DL block */
	}
	/* Pass 1: the whole block must frame, or nothing is reported. */
	while ((rc = twr_dl_next(dl, dl_len, &off, &e)) == 1) {
	}
	if (rc != 0) {
		return -EBADMSG;
	}
	/* Pass 2: keep ours. */
	off = 0;
	while (n < max && twr_dl_next(dl, dl_len, &off, &e) == 1) {
		struct dl_rx_out o;

		memset(&o, 0, sizeof(o));
		if (take(&e, my_eui, my_addr, want_grant, &o)) {
			out[n++] = o;
		}
	}
	return n;
}

int dl_rx_config_p100(const struct twr_dl_config *c, uint16_t *m100, uint16_t *s100)
{
	if (c == NULL || m100 == NULL || s100 == NULL) {
		return -EINVAL;
	}
	if (c->moving_p < 1u || c->moving_p > c->static_p || c->static_p > 3000u) {
		return -EINVAL;
	}
	*m100 = c->moving_p;
	*s100 = c->static_p;
	return 0;
}

void dl_rx_grant_event(const struct twr_dl_grant *g, struct uwb_net_event *ev)
{
	if (g == NULL || ev == NULL) {
		return;
	}
	memset(ev, 0, sizeof(*ev));
	ev->kind           = UWB_EV_GRANT;
	ev->relay_grant    = true;
	ev->g_short_addr   = g->short_addr;
	ev->g_lease        = g->lease_sf;
	ev->resv_slot      = g->r.slot_a;
	ev->resv_slot_b    = g->r.slot_b;
	ev->resv_period_sf = g->r.period_sf;
	ev->resv_phase     = g->r.phase;
}

void dl_rx_config_event(const struct twr_dl_config *c, struct uwb_net_event *ev)
{
	if (c == NULL || ev == NULL) {
		return;
	}
	memset(ev, 0, sizeof(*ev));
	ev->kind           = UWB_EV_CONFIG;
	ev->relay_cfg      = true;
	ev->resv_slot      = c->r.slot_a;
	ev->resv_slot_b    = c->r.slot_b;
	ev->resv_period_sf = c->r.period_sf;
	ev->resv_phase     = c->r.phase;
}

int dl_rx_config_set(const struct twr_dl_config *c, struct uwb_config_set *out)
{
	if (c == NULL || out == NULL) {
		return -EINVAL;
	}
	uint32_t mv = ((uint32_t)c->moving_p + 1u) / 2u;
	uint32_t st = ((uint32_t)c->static_p + 1u) / 2u;

	/* Plan 5: a period past UWB_CFG_SF_MAX superframes is clamped, not refused: the superframe
	 * pair is only what the KEEPALIVE reports (the gateway clamps the same way); the exact
	 * periods are applied with dl_rx_config_p100() / uwb_dl_set_p100(). */
	if (mv > UWB_CFG_SF_MAX) {
		mv = UWB_CFG_SF_MAX;
	}
	if (st > UWB_CFG_SF_MAX) {
		st = UWB_CFG_SF_MAX;
	}
	memset(out, 0, sizeof(*out));
	out->moving_sf  = (uint8_t)mv;
	out->static_sf  = (uint8_t)st;
	out->action     = c->action;
	out->action_arg = c->arg;
	out->act_seq    = c->act_seq;
	return 0;
}
