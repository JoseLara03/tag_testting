#include "../../src/cal_run_math.h"
#include "../../src/cal_math.h"
#include <stdio.h>

static int fails;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); fails++; } } while (0)

/* `cal <mm>` (stock Qorvo responder, non-addressed poll) and `cal <mm> <id>`
 * (an ANCLA anchor: addressed poll, id = low byte of its short address). */
static void test_parse_cmd(void)
{
    uint32_t mm = 0;
    uint8_t id = 99;

    CHECK(cal_run_parse_cmd("1500", &mm, &id) && mm == 1500 && id == 0);
    CHECK(cal_run_parse_cmd("1500 3", &mm, &id) && mm == 1500 && id == 3);
    CHECK(cal_run_parse_cmd("2000 1", &mm, &id) && mm == 2000 && id == 1);
    CHECK(cal_run_parse_cmd("2000 255", &mm, &id) && id == 255);
    CHECK(!cal_run_parse_cmd("2000 0", &mm, &id));     /* 0 is "no id" */
    CHECK(!cal_run_parse_cmd("2000 256", &mm, &id));
    CHECK(!cal_run_parse_cmd("2000 x", &mm, &id));
    CHECK(!cal_run_parse_cmd("2000 3 4", &mm, &id));
    CHECK(!cal_run_parse_cmd("2000 ", &mm, &id));
    CHECK(!cal_run_parse_cmd("0", &mm, &id));
    CHECK(!cal_run_parse_cmd("", &mm, &id));
    CHECK(!cal_run_parse_cmd("abc", &mm, &id));
}

int main(void)
{
    fails += cal_run_math_selftest();
    test_parse_cmd();
    printf("cal_run_math: %d failure(s)\n", fails);
    return fails == 0 ? 0 : 1;
}
