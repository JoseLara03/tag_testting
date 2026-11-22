#include "uwb_dl.h"
#include <errno.h>
#include <stdio.h>
#include <string.h>

static int g_fail = 0;
#define CHECK(c) do { if(!(c)){ printf("FAIL %s:%d %s\n",__FILE__,__LINE__,#c); g_fail++; } } while(0)

static struct uwb_config_set mk(uint8_t m, uint8_t s, uint8_t a, uint8_t arg, uint8_t seq)
{
    struct uwb_config_set c;
    memset(&c, 0, sizeof(c));
    c.moving_sf = m; c.static_sf = s; c.action = a; c.action_arg = arg; c.act_seq = seq;
    return c;
}

static void test_init_defaults(void)
{
    struct uwb_dl d;
    memset(&d, 0xAA, sizeof(d));
    uwb_dl_init(&d);
    CHECK(d.moving_sf == 1 && d.static_sf == 25 && d.act_seq == 0);
}

static void test_apply_periods(void)
{
    struct uwb_dl d; uwb_dl_init(&d);
    struct uwb_config_set c = mk(2, 10, UWB_CFG_ACT_NONE, 0, 0);
    CHECK(uwb_dl_apply(&d, &c, false, 0) == UWB_DL_EFF_NONE);
    CHECK(d.moving_sf == 2 && d.static_sf == 10);
    c = mk(5, 5, 0, 0, 0);
    CHECK(uwb_dl_apply(&d, &c, false, 0) == UWB_DL_EFF_NONE);
    c = mk(1, 25, 0, 0, 0);
    CHECK(uwb_dl_apply(&d, &c, false, 0) == UWB_DL_EFF_NONE);
    CHECK(d.moving_sf == 1 && d.static_sf == 25);
}

static void test_apply_rejects_invalid(void)
{
    struct uwb_dl d; uwb_dl_init(&d);
    struct uwb_config_set bad[3] = { mk(0, 25, 0, 0, 0), mk(6, 5, 0, 0, 0), mk(1, 26, 0, 0, 0) };
    for (int i = 0; i < 3; i++) {
        CHECK(uwb_dl_apply(&d, &bad[i], true, 0) == -EINVAL);
        CHECK(d.moving_sf == 1 && d.static_sf == 25 && d.act_seq == 0);
    }
}

static void test_identify_once(void)
{
    struct uwb_dl d; uwb_dl_init(&d);
    struct uwb_config_set c = mk(1, 25, UWB_CFG_ACT_IDENTIFY, 0, 4);
    CHECK(uwb_dl_apply(&d, &c, false, 0) == UWB_DL_EFF_IDENTIFY);
    CHECK(d.act_seq == 4);
    CHECK(uwb_dl_apply(&d, &c, false, 0) == UWB_DL_EFF_NONE);
}

static void test_cancel_matching_epoch(void)
{
    struct uwb_dl d; uwb_dl_init(&d);
    struct uwb_config_set c = mk(1, 25, UWB_CFG_ACT_CANCEL, 9, 3);
    CHECK(uwb_dl_apply(&d, &c, true, 9) == UWB_DL_EFF_CANCEL);
    CHECK(d.act_seq == 3);
}

static void test_cancel_wrong_epoch_is_noop(void)
{
    struct uwb_dl d; uwb_dl_init(&d);
    struct uwb_config_set c = mk(1, 25, UWB_CFG_ACT_CANCEL, 8, 3);
    CHECK(uwb_dl_apply(&d, &c, true, 9) == UWB_DL_EFF_NONE);
    CHECK(d.act_seq == 3);
    c = mk(1, 25, UWB_CFG_ACT_CANCEL, 9, 5);
    CHECK(uwb_dl_apply(&d, &c, false, 9) == UWB_DL_EFF_NONE);
    CHECK(d.act_seq == 5);
}

static void test_listen_skip_by_state(void)
{
    struct uwb_dl d; uwb_dl_init(&d);
    d.moving_sf = 3; d.static_sf = 12;
    CHECK(uwb_dl_listen_skip(&d, true) == 3);
    CHECK(uwb_dl_listen_skip(&d, false) == 12);
}

static void test_window_fits_seat0_slot1(void)
{
    CHECK(uwb_dl_window_fits(5000u, 12000u));
}

static void test_window_does_not_fit_slot3(void)
{
    CHECK(!uwb_dl_window_fits(9000u, 12000u));
}

static void test_window_exact_boundary(void)
{
    CHECK(uwb_dl_window_fits(6000u, 12000u));
    CHECK(!uwb_dl_window_fits(6001u, 12000u));
}

int main(void)
{
    test_init_defaults();
    test_apply_periods();
    test_apply_rejects_invalid();
    test_identify_once();
    test_cancel_matching_epoch();
    test_cancel_wrong_epoch_is_noop();
    test_listen_skip_by_state();
    test_window_fits_seat0_slot1();
    test_window_does_not_fit_slot3();
    test_window_exact_boundary();
    if (g_fail) { printf("uwb_dl: %d FAILED\n", g_fail); return 1; }
    printf("uwb_dl: ALL TESTS PASSED\n");
    return 0;
}
