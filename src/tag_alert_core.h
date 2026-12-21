#ifndef TAG_ALERT_CORE_H
#define TAG_ALERT_CORE_H

/*
 * Pure tag-side alert state: epoch, active/cancelling, repeat scheduling.
 * No Zephyr, no NVS, no radio -- see src/tag_alert.c for the glue that wraps
 * this with a k_mutex and persists the epoch. Design: see
 * spec/2026-08-16-uwb-help-alert-design.md §3/§5.
 */

#include <stdint.h>
#include <stdbool.h>
#include "uwb_frame_802_15_4z.h"   /* UWB_ALERT_TTL_INIT */

/* Tuning constants (design §5 / plan Global Constraints), all in one place. */
#define ALERT_REPEAT_MS       10000u
#define ALERT_CANCEL_REPEATS  6u
#define ALERT_TTL_INIT        UWB_ALERT_TTL_INIT
#define ALERT_DEDUP_N         16
#define ALERT_DEDUP_AGE_MS    30000u

typedef enum { TAG_ALERT_OFF, TAG_ALERT_HELP, TAG_ALERT_CANCELLING } tag_alert_st_t;

struct tag_alert_core {
    tag_alert_st_t state;
    uint8_t  epoch;
    uint8_t  repeat_seq;
    uint8_t  cancels_left;
    uint32_t next_tx_ms;
    bool     armed;        /* a TX is due */
};

void tag_alert_core_init(struct tag_alert_core *c, uint8_t epoch_from_nvs);
/* Boot-time resume of a persisted HELP (call right after _init()): HELP at the
 * stored epoch, due immediately. Deliberately NOT _raise(), which burns a new
 * epoch -- a tag that browns out mid-emergency must come back with the same
 * one. */
void tag_alert_core_resume(struct tag_alert_core *c);

/* ---- NVS record (storage id 3) ----
 * { epoch; active; crc } -- written only on a state change (raise, or the end
 * of the bounded CANCEL sequence), never per 10 s repeat. "active" means a HELP
 * is the tag's current condition, not "the CANCELLING countdown is running": a
 * reset mid-CANCEL resumes the HELP rather than going quiet before the
 * gateway has seen the cancel. Pure so the boot decision is host-tested. */
struct tag_alert_rec {
    uint8_t  epoch;
    uint8_t  active;
    uint16_t crc;     /* low 16 bits of cal_crc32() over epoch and active */
};
void tag_alert_rec_encode(struct tag_alert_rec *r, uint8_t epoch, bool active);
/* What the tag boots with. `len` is what storage_read() returned.
 *   valid record               -> its epoch, resume = (active == 1)
 *   full-length, CRC/payload bad -> its epoch kept (a restarted counter would
 *                                  make the next HELP look older than one the
 *                                  gateway already latched), resume = false: a
 *                                  corrupt blob never starts an alert
 *   anything else (missing, short, long, read error) -> epoch 0, no resume. */
void tag_alert_rec_decode(const void *buf, int len, uint8_t *epoch, bool *resume);
/* Returns true if the epoch advanced (caller must persist it). A raise while
 * already in HELP is a no-op returning false -- a second double-press must
 * not burn an epoch or restart the repeat count. */
bool tag_alert_core_raise(struct tag_alert_core *c, uint32_t now_ms);
/* No-op unless currently in HELP. Epoch is left unchanged -- the CANCEL
 * names the epoch it is cancelling. */
void tag_alert_core_cancel(struct tag_alert_core *c, uint32_t now_ms);
/* Called each superframe. true => build and transmit a frame with *out. */
bool tag_alert_core_due(struct tag_alert_core *c, uint32_t now_ms,
                        uint8_t *state_out, uint8_t *epoch_out, uint8_t *rep_out);
/* Call after a successful TX: advances repeat_seq / counts down cancels. */
void tag_alert_core_sent(struct tag_alert_core *c, uint32_t now_ms);

/* True while a frame is still owed: HELP (repeats forever) or CANCELLING
 * (until the last of ALERT_CANCEL_REPEATS is sent). This, not "HELP active",
 * is what makes the runner schedule UWB_ACT_SEND_ALERT. */
bool tag_alert_core_pending(const struct tag_alert_core *c);

#endif /* TAG_ALERT_CORE_H */
