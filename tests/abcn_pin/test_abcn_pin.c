/* Cross-repo pin (plan 4 Task 12, R10/R11): the tag's copies of the ANCLA ABCN
 * layout (src/sf_sync.h SF_ABCN_*, src/anchor_tab.h ANCHOR_TAB_ABCN_PHASES)
 * against ANCLA's own src/abcn_sched.h. The runner's BUILD_ASSERT on
 * T_ABCN_MS only checks the tag against itself; this is the check that fails
 * when the anchor side moves. Needs the ANCLA repo next to this one:
 *
 *   gcc -std=c99 -Wall -Wextra -Werror -Isrc -I../ANCLA_ESP32S3/tests/ccp_frame/shim \
 *       -I../ANCLA_ESP32S3/src -I../ANCLA_ESP32S3/tests/mac_budget/shim \
 *       -o t.exe tests/abcn_pin/test_abcn_pin.c
 */
#include <stdio.h>

#include "abcn_sched.h"   /* ANCLA */
#include "anchor_tab.h"
#include "sf_sync.h"

static int g_fail;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); g_fail++; } } while (0)

int main(void)
{
	CHECK(SF_ABCN_RM0_UUS == ABCN_RM0_UUS);
	CHECK(SF_ABCN_SLOT_UUS == ABCN_SLOT_UUS);
	CHECK(SF_ABCN_N_SLOTS == ABCN_N_SLOTS);
	CHECK(SF_ABCN_GDL_SLOT == ABCN_GDL_SLOT);
	CHECK(SF_ABCN_REGION_END_UUS == ABCN_REGION_END_UUS);
	CHECK(ANCHOR_TAB_ABCN_PHASES == ABCN_PHASES);
	/* The tag's ms rounding of the region end (the runner's T_ABCN_MS). */
	CHECK(SF_T_ABCN_MS ==
	      (uint32_t)(((uint64_t)ABCN_REGION_END_UUS * 1025641ULL + 999999999ULL) / 1000000000ULL));
	/* The hi32 scale the slot deduction inverts (ANCLA LOCAL_UUS_TO_HI32). */
	CHECK(SF_ABCN_UUS_TO_HI32(ABCN_SLOT_UUS) == (uint32_t)(((uint64_t)ABCN_SLOT_UUS * 65536ULL) >> 8));
	if (g_fail) {
		printf("abcn_pin: %d FAILED\n", g_fail);
		return 1;
	}
	printf("abcn_pin: ALL TESTS PASSED\n");
	return 0;
}
