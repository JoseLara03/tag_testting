#include "tag_alert_core.h"
#include <stdio.h>
#include <string.h>

static int g_fail = 0;
#define CHECK(c) do { if(!(c)){ printf("FAIL %s:%d %s\n",__FILE__,__LINE__,#c); g_fail++; } } while(0)

static void test_raise_advances_epoch_once(void)
{
    struct tag_alert_core c;
    tag_alert_core_init(&c, 0);

    CHECK(tag_alert_core_raise(&c, 1000) == true);
    CHECK(c.state == TAG_ALERT_HELP);
    CHECK(c.epoch == 1);
    CHECK(c.repeat_seq == 0);

    uint8_t st, ep, rep;
    CHECK(tag_alert_core_due(&c, 1000, &st, &ep, &rep) == true);
    CHECK(st == UWB_ALERT_STATE_HELP && ep == 1 && rep == 0);
}

static void test_double_raise_is_noop(void)
{
    struct tag_alert_core c;
    tag_alert_core_init(&c, 5);

    CHECK(tag_alert_core_raise(&c, 0) == true);
    CHECK(c.epoch == 6);

    /* A second double-press while already HELP must not burn another epoch
     * or restart the repeat sequence. */
    tag_alert_core_sent(&c, 0);   /* repeat_seq now 1 */
    CHECK(tag_alert_core_raise(&c, 100) == false);
    CHECK(c.epoch == 6);
    CHECK(c.repeat_seq == 1);
    CHECK(c.state == TAG_ALERT_HELP);
}

static void test_help_repeats_forever(void)
{
    struct tag_alert_core c;
    tag_alert_core_init(&c, 0);
    tag_alert_core_raise(&c, 0);

    uint32_t now = 0;
    for (int i = 0; i < 100; i++) {
        uint8_t st, ep, rep;
        CHECK(tag_alert_core_due(&c, now, &st, &ep, &rep) == true);
        CHECK(st == UWB_ALERT_STATE_HELP);
        tag_alert_core_sent(&c, now);
        CHECK(c.state == TAG_ALERT_HELP);   /* never stops on its own */
        now += ALERT_REPEAT_MS;
    }
    CHECK(c.repeat_seq == 100);
}

static void test_cancel_keeps_epoch_and_stops_after_n(void)
{
    struct tag_alert_core c;
    tag_alert_core_init(&c, 0);
    tag_alert_core_raise(&c, 0);
    CHECK(c.epoch == 1);

    tag_alert_core_cancel(&c, 500);
    CHECK(c.state == TAG_ALERT_CANCELLING);
    CHECK(c.epoch == 1);            /* unchanged: names the epoch cancelled */
    CHECK(c.repeat_seq == 0);
    CHECK(c.cancels_left == ALERT_CANCEL_REPEATS);

    uint32_t now = 500;
    unsigned sends = 0;
    while (c.state == TAG_ALERT_CANCELLING) {
        uint8_t st, ep, rep;
        CHECK(tag_alert_core_due(&c, now, &st, &ep, &rep) == true);
        CHECK(st == UWB_ALERT_STATE_CANCEL);
        CHECK(ep == 1);
        tag_alert_core_sent(&c, now);
        sends++;
        now += ALERT_REPEAT_MS;
        CHECK(sends <= ALERT_CANCEL_REPEATS);   /* guard against a runaway loop */
    }
    CHECK(sends == ALERT_CANCEL_REPEATS);
    CHECK(c.state == TAG_ALERT_OFF);

    /* Off for good: no further TX due. */
    uint8_t st, ep, rep;
    CHECK(tag_alert_core_due(&c, now, &st, &ep, &rep) == false);
}

/* Bench 2026-12-18 (H7): the runner fed the FSM's alert_pending from
 * tag_alert_active(), which is false while CANCELLING, so no CANCEL frame was
 * ever sent, the core never reached OFF, the NVS record stayed active and every
 * reboot resumed the cancelled HELP. "A frame is still owed" is its own
 * predicate: HELP or CANCELLING, until the last CANCEL is sent. */
static void test_pending_covers_cancelling(void)
{
    struct tag_alert_core c;
    uint32_t now = 0;

    tag_alert_core_init(&c, 0);
    CHECK(!tag_alert_core_pending(&c));
    tag_alert_core_raise(&c, now);
    CHECK(tag_alert_core_pending(&c));
    tag_alert_core_cancel(&c, now);
    for (unsigned i = 0; i < ALERT_CANCEL_REPEATS; i++) {
        CHECK(tag_alert_core_pending(&c));   /* a CANCEL is still owed */
        CHECK(tag_alert_core_due(&c, now, NULL, NULL, NULL));
        tag_alert_core_sent(&c, now);
        now += ALERT_REPEAT_MS;
    }
    CHECK(c.state == TAG_ALERT_OFF);
    CHECK(!tag_alert_core_pending(&c));
}

static void test_cancel_from_off_is_noop(void)
{
    struct tag_alert_core c;
    tag_alert_core_init(&c, 3);

    tag_alert_core_cancel(&c, 0);
    CHECK(c.state == TAG_ALERT_OFF);
    CHECK(c.epoch == 3);

    uint8_t st, ep, rep;
    CHECK(tag_alert_core_due(&c, 0, &st, &ep, &rep) == false);
}

static void test_raise_during_cancelling_starts_new_epoch(void)
{
    struct tag_alert_core c;
    tag_alert_core_init(&c, 0);
    tag_alert_core_raise(&c, 0);       /* epoch 1, HELP */
    tag_alert_core_cancel(&c, 100);    /* CANCELLING, epoch still 1 */
    CHECK(c.state == TAG_ALERT_CANCELLING);

    CHECK(tag_alert_core_raise(&c, 200) == true);
    CHECK(c.state == TAG_ALERT_HELP);
    CHECK(c.epoch == 2);               /* a genuinely new emergency */
    CHECK(c.repeat_seq == 0);

    uint8_t st, ep, rep;
    CHECK(tag_alert_core_due(&c, 200, &st, &ep, &rep) == true);
    CHECK(st == UWB_ALERT_STATE_HELP && ep == 2);
}

static void test_now_ms_wrap(void)
{
    struct tag_alert_core c;
    tag_alert_core_init(&c, 0);

    /* Raise right before the 32-bit wrap, then let the schedule cross it. */
    uint32_t near_wrap = 0xFFFFFFFFu - 100;
    CHECK(tag_alert_core_raise(&c, near_wrap) == true);

    uint8_t st, ep, rep;
    CHECK(tag_alert_core_due(&c, near_wrap, &st, &ep, &rep) == true);
    tag_alert_core_sent(&c, near_wrap);   /* next_tx_ms = near_wrap + 10000, wraps */

    /* Not due yet, just after the raise (signed-difference comparison must
     * not be fooled by the wrap). */
    CHECK(tag_alert_core_due(&c, near_wrap + 1, &st, &ep, &rep) == false);

    /* Once the wrapped deadline is reached, it still fires. */
    uint32_t deadline = near_wrap + ALERT_REPEAT_MS;   /* wraps past 0xFFFFFFFF */
    CHECK(tag_alert_core_due(&c, deadline, &st, &ep, &rep) == true);
}

/* ---- hardening T7: the NVS record (id 3) the tag boots from ---- */

static void test_record_roundtrip(void)
{
    struct tag_alert_rec r;
    uint8_t epoch = 99;
    bool resume = false;

    CHECK(sizeof(r) == 4);   /* the on-flash layout: no padding */
    tag_alert_rec_encode(&r, 7, true);
    tag_alert_rec_decode(&r, (int)sizeof(r), &epoch, &resume);
    CHECK(epoch == 7 && resume == true);
    tag_alert_rec_encode(&r, 200, false);
    tag_alert_rec_decode(&r, (int)sizeof(r), &epoch, &resume);
    CHECK(epoch == 200 && resume == false);
}

/* A record that fails its CRC must never start a HELP at boot, and must not
 * throw the epoch away either: a restarted epoch counter would make the next
 * HELP look older than one the gateway already latched. */
static void test_corrupt_blob_loads_inactive(void)
{
    struct tag_alert_rec r;
    uint8_t epoch = 0;
    bool resume = true;

    tag_alert_rec_encode(&r, 42, true);
    r.crc ^= 0x0100u;                                  /* bad CRC, active=1 */
    tag_alert_rec_decode(&r, (int)sizeof(r), &epoch, &resume);
    CHECK(resume == false);
    CHECK(epoch == 42);

    tag_alert_rec_encode(&r, 42, true);
    r.active = 2;                                      /* a flipped payload bit */
    tag_alert_rec_decode(&r, (int)sizeof(r), &epoch, &resume);
    CHECK(resume == false && epoch == 42);

    /* Erased flash (all 0xFF) is not a valid record. */
    memset(&r, 0xFF, sizeof(r));
    resume = true;
    tag_alert_rec_decode(&r, (int)sizeof(r), &epoch, &resume);
    CHECK(resume == false);
}

static void test_missing_or_short_record_is_inactive(void)
{
    struct tag_alert_rec r;
    uint8_t epoch = 9;
    bool resume = true;

    tag_alert_rec_encode(&r, 5, true);
    tag_alert_rec_decode(&r, 0, &epoch, &resume);          /* nothing stored */
    CHECK(resume == false && epoch == 0);
    resume = true;
    tag_alert_rec_decode(&r, -2, &epoch, &resume);         /* storage_read error */
    CHECK(resume == false && epoch == 0);
    resume = true;
    tag_alert_rec_decode(&r, 3, &epoch, &resume);          /* short: unusable */
    CHECK(resume == false && epoch == 0);
    resume = true;
    tag_alert_rec_decode(&r, (int)sizeof(r) + 4, &epoch, &resume);   /* too long */
    CHECK(resume == false && epoch == 0);
}

/* The state machine after a resume: HELP at the stored epoch, due at once, and
 * the next raise does not burn an epoch. A cancel then ends it. */
static void test_resume_then_cancel(void)
{
    struct tag_alert_core c;

    tag_alert_core_init(&c, 42);
    tag_alert_core_resume(&c);
    CHECK(c.state == TAG_ALERT_HELP && c.epoch == 42 && c.armed);
    uint8_t st, ep, rep;
    CHECK(tag_alert_core_due(&c, 0, &st, &ep, &rep));
    CHECK(st == UWB_ALERT_STATE_HELP && ep == 42);
    CHECK(tag_alert_core_raise(&c, 10) == false);          /* already HELP */
    tag_alert_core_cancel(&c, 20);
    CHECK(c.state == TAG_ALERT_CANCELLING && c.epoch == 42);
}

int main(void)
{
    test_raise_advances_epoch_once();
    test_double_raise_is_noop();
    test_help_repeats_forever();
    test_cancel_keeps_epoch_and_stops_after_n();
    test_cancel_from_off_is_noop();
    test_pending_covers_cancelling();
    test_raise_during_cancelling_starts_new_epoch();
    test_now_ms_wrap();
    test_record_roundtrip();
    test_corrupt_blob_loads_inactive();
    test_missing_or_short_record_is_inactive();
    test_resume_then_cancel();
    printf(g_fail ? "FAILED %d\n" : "OK\n", g_fail);
    return g_fail ? 1 : 0;
}
