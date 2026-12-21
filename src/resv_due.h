/*
 * Copyright (c) 2026 Innovaforce
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Deterministic reservation arithmetic of the TWR multi-hop MAC (spec 5.9, plan 5): the
 * periods in units of 100 ms, the superframes a reservation occupies, when a tag transmits,
 * and the lease. Pure C, no Zephyr. ANCLA_ESP32S3 owns this file; the tag carries a
 * byte-identical copy (same rule as twr_frame.{c,h}), so the gateway that plans a reservation
 * and the tag that follows it cannot disagree about what "due" means.
 *
 * A reservation is `struct twr_resv` {slot_a, slot_b, phase, period_sf} (twr_frame.h). The tag
 * transmits in slot_a (and slot_b when it is not 0xFF) of every superframe whose frame counter
 * satisfies fc % period_sf == phase % period_sf. That is the occurrence; occurrence number
 * n = fc / period_sf. While MOVING a tag uses every occurrence. STATIC reuses the same
 * reservation less often: one occurrence in `ratio` (n % ratio == 0), so a state change needs
 * no downlink. The frame counter is 32 bits: n restarts its count once per 2^32 superframes
 * (13 years at 200 ms); a non-power-of-two period then loses one occurrence, which is ignored.
 */
#ifndef RESV_DUE_H
#define RESV_DUE_H

#include <stdbool.h>
#include <stdint.h>

#include "twr_frame.h"

#define RESV_P100_MIN        1u      /* 100 ms */
#define RESV_P100_MAX        3000u   /* 300 s */
#define RESV_SF_MS           200u
#define RESV_NONE_SLOT       0xFFu
/* 10 Hz = two slots per superframe: only the 100 ms cadence uses slot_b. */
#define RESV_P100_TWO_SLOTS  1u

/* Lease margin over 3 x period, superframes (the realistic missed beacons). */
#define RESV_LEASE_MARGIN_SF 4u
#define RESV_LEASE_MIN_SF    75u     /* == GW_LEASE_SF, the pre-plan-5 lease */
#define RESV_LEASE_MAX_SF    0xFFFFu

/* Whole superframes of a period in 100 ms units: p <= 2 -> 1, else ceil(p / 2). 0 for 0 or
 * > RESV_P100_MAX (invalid). */
uint16_t resv_period_sf(uint16_t p100);

/* Slots per occurrence: 2 for the 100 ms cadence, else 1. 0 for an invalid period. */
uint8_t  resv_slots(uint16_t p100);

/* STATIC occurrences per used one: ceil(static_sf / moving_sf), >= 1. 1 when either is invalid. */
uint16_t resv_ratio(uint16_t moving_p100, uint16_t static_p100);

/* True when the reservation is valid (period_sf >= 1, slot_a != 0xFF). */
bool     resv_valid(const struct twr_resv *r);

/* True when superframe `fc` is an occurrence of r (and, when !moving, one of the 1-in-ratio
 * used ones). `ratio` 0 is read as 1. False for an invalid reservation. */
bool     resv_due(const struct twr_resv *r, uint32_t fc, uint16_t ratio, bool moving);

/* Superframes from `fc` to the next due superframe strictly after it (>= 1); 0 for an invalid
 * reservation. Bounded: at most period_sf * ratio. */
uint32_t resv_next_due(const struct twr_resv *r, uint32_t fc, uint16_t ratio, bool moving);

/* Lease for a tag whose slowest declared cadence is static_p100: max(RESV_LEASE_MIN_SF,
 * 3 x period_sf(static_p100) + RESV_LEASE_MARGIN_SF), capped to a u16. Invalid -> the minimum. */
uint16_t resv_lease_sf(uint16_t static_p100);

#endif /* RESV_DUE_H */
