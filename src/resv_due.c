/*
 * Copyright (c) 2026 Innovaforce
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#include "resv_due.h"

uint16_t resv_period_sf(uint16_t p100)
{
	if (p100 < RESV_P100_MIN || p100 > RESV_P100_MAX) {
		return 0;
	}
	return (uint16_t)((p100 + 1u) / 2u);
}

uint8_t resv_slots(uint16_t p100)
{
	if (p100 < RESV_P100_MIN || p100 > RESV_P100_MAX) {
		return 0;
	}
	return p100 == RESV_P100_TWO_SLOTS ? 2u : 1u;
}

uint16_t resv_ratio(uint16_t moving_p100, uint16_t static_p100)
{
	uint16_t m = resv_period_sf(moving_p100);
	uint16_t s = resv_period_sf(static_p100);

	if (m == 0 || s == 0 || s <= m) {
		return 1u;
	}
	return (uint16_t)(((uint32_t)s + m - 1u) / m);
}

bool resv_valid(const struct twr_resv *r)
{
	return r != NULL && r->period_sf >= 1u && r->slot_a != RESV_NONE_SLOT;
}

bool resv_due(const struct twr_resv *r, uint32_t fc, uint16_t ratio, bool moving)
{
	if (!resv_valid(r)) {
		return false;
	}
	uint32_t p = r->period_sf;

	if ((fc % p) != ((uint32_t)r->phase % p)) {
		return false;
	}
	if (moving || ratio <= 1u) {
		return true;
	}
	return ((fc / p) % ratio) == 0u;
}

uint32_t resv_next_due(const struct twr_resv *r, uint32_t fc, uint16_t ratio, bool moving)
{
	if (!resv_valid(r)) {
		return 0;
	}
	uint32_t p = r->period_sf;
	uint32_t d = ((uint32_t)r->phase % p + p - (fc % p)) % p;

	if (d == 0u) {
		d = p;
	}
	if (moving || ratio <= 1u) {
		return d;
	}
	/* The occurrence at fc + d has number (fc + d) / p; step to the next one with n % ratio == 0. */
	uint32_t n = (fc + d) / p;
	uint32_t add = (ratio - (n % ratio)) % ratio;

	return d + add * p;
}

uint16_t resv_lease_sf(uint16_t static_p100)
{
	uint32_t sf = resv_period_sf(static_p100);
	uint32_t l = 3u * sf + RESV_LEASE_MARGIN_SF;

	if (sf == 0u || l < RESV_LEASE_MIN_SF) {
		l = RESV_LEASE_MIN_SF;
	}
	return (uint16_t)(l > RESV_LEASE_MAX_SF ? RESV_LEASE_MAX_SF : l);
}
