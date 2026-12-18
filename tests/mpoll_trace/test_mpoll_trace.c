#include <stdio.h>
#include <string.h>

#include "mpoll_trace_core.h"

static int fails;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); fails++; } } while (0)

/* 64 cycles per us (nRF52833 k_cycle clock). */
static void test_deltas_and_stats(void)
{
	struct mpoll_trace t;
	char line[32];

	mpoll_trace_init(&t, 64u);
	for (unsigned i = 0; i < 3; i++) {
		uint32_t base = 100000u * (i + 1u);

		mpoll_trace_mark(&t, MPT_MP_RX_DET, base);
		mpoll_trace_mark(&t, MPT_MP_RD_TS, base + 64u * 10u);
		mpoll_trace_mark(&t, MPT_MP_RD_DIAG, base + 64u * 40u);
		mpoll_trace_mark(&t, MPT_MP_RD_DATA, base + 64u * 100u);
		mpoll_trace_mark(&t, MPT_MP_REARM, base + 64u * (130u + i * 10u));
	}
	/* RD_TS: always 10 us. REARM: 30, 40, 50 us. */
	CHECK(mpoll_trace_fmt(&t, MPT_MP_RD_TS, line, sizeof(line)));
	CHECK(strcmp(line, "M1 3 10/10/10") == 0);
	CHECK(mpoll_trace_fmt(&t, MPT_MP_REARM, line, sizeof(line)));
	CHECK(strcmp(line, "M4 3 30/40/50") == 0);
	CHECK(mpoll_trace_fmt(&t, MPT_MP_RD_DIAG, line, sizeof(line)));
	CHECK(strcmp(line, "M3 3 30/30/30") == 0);
	/* RX_DET opens a sequence: no delta, no row. */
	CHECK(!mpoll_trace_fmt(&t, MPT_MP_RX_DET, line, sizeof(line)));
	/* A path that never ran has no row. */
	CHECK(!mpoll_trace_fmt(&t, MPT_AB_REARM, line, sizeof(line)));
}

static void test_wrap_and_cap(void)
{
	struct mpoll_trace t;
	char line[32];

	mpoll_trace_init(&t, 64u);
	mpoll_trace_mark(&t, MPT_AB_RX_DET, 0xFFFFFF00u);
	mpoll_trace_mark(&t, MPT_AB_RD_DIAG, 0xFFFFFF00u + 64u * 480u);   /* wraps */
	CHECK(mpoll_trace_fmt(&t, MPT_AB_RD_DIAG, line, sizeof(line)));
	CHECK(strcmp(line, "A3 1 480/480/480") == 0);
	mpoll_trace_mark(&t, MPT_AB_RX_DET, 1000u);
	mpoll_trace_mark(&t, MPT_AB_RD_DIAG, 1000u + 64u * 5000u);
	CHECK(mpoll_trace_fmt(&t, MPT_AB_RD_DIAG, line, sizeof(line)));
	CHECK(strcmp(line, "A3 2 480/999/999") == 0);   /* capped at 999 */
	CHECK(strlen(line) <= 19);
}

static void test_ring_and_reset(void)
{
	struct mpoll_trace t;

	mpoll_trace_init(&t, 64u);
	for (unsigned i = 0; i < 100; i++) {
		mpoll_trace_mark(&t, MPT_MP_RX_DET, i);
	}
	CHECK(t.n_marks == 100u);
	CHECK(t.ring[(100u - 1u) % MPOLL_TRACE_RING].tag == MPT_MP_RX_DET);
	mpoll_trace_reset(&t);
	CHECK(t.n_marks == 0u && t.cnt[MPT_MP_RD_TS] == 0u);
	/* An out-of-range tag is ignored. */
	mpoll_trace_mark(&t, 200u, 5u);
	CHECK(t.n_marks == 0u);
}

int main(void)
{
	test_deltas_and_stats();
	test_wrap_and_cap();
	test_ring_and_reset();
	if (fails) {
		printf("mpoll_trace: %d FAILED\n", fails);
		return 1;
	}
	printf("mpoll_trace: ALL TESTS PASSED\n");
	return 0;
}
