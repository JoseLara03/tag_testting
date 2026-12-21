#ifndef UWB_DL_H_
#define UWB_DL_H_

#include <stdint.h>
#include <stdbool.h>
#include "uwb_frame_802_15_4z.h"

/* Pure (Zephyr-free) tag downlink state: the two update periods set by the
 * gateway's CONFIG_SET, the identify/cancel actions, and the RX-window budget.
 * Deliberately does NOT include uwb_net.h: uwb_net.h embeds struct uwb_dl. */

#define UWB_DL_WINDOW_US     4000u  /* RX window from the start of the KEEPALIVE TX */
#define UWB_DL_ARM_MARGIN_US 2000u  /* margin before the BLINK TX */
#define UWB_IDENTIFY_MS      30000u /* identify (blue LED 4 Hz) duration */

struct uwb_dl {
    uint8_t moving_sf;
    uint8_t static_sf;
    uint8_t act_seq;
    /* Plan 5: the same two periods in units of 100 ms (1..3000), the TWR
     * cell's exact cadence. moving_sf / static_sf are the superframe view the
     * KEEPALIVE reports (ceil(p / 2) clamped to UWB_CFG_SF_MAX); uwb_dl_apply()
     * sets both from the superframes (p = 2 x sf), uwb_dl_set_p100() overrides
     * the 100 ms pair with the exact one. */
    uint16_t moving_p100;
    uint16_t static_p100;
};

enum uwb_dl_effect {
    UWB_DL_EFF_NONE = 0,
    UWB_DL_EFF_CANCEL = 1,
    UWB_DL_EFF_IDENTIFY = 2,
};

/* Boot defaults: moving 1, static 25, act_seq 0. */
void uwb_dl_init(struct uwb_dl *d);

/* Apply a CONFIG_SET. -EINVAL (nothing changes) unless
 * 1 <= moving_sf <= static_sf <= UWB_CFG_SF_MAX. Otherwise takes the periods
 * and returns the effect. act_seq is stored whenever action != 0. */
int uwb_dl_apply(struct uwb_dl *d, const struct uwb_config_set *c,
                 bool alert_active, uint8_t alert_epoch);

/* The exact periods of a TWR CONFIG: -EINVAL (nothing changes) unless
 * 1 <= m <= s <= 3000; also refreshes the superframe view. */
int uwb_dl_set_p100(struct uwb_dl *d, uint16_t m, uint16_t s);

/* Superframes between updates: moving_sf if moving, else static_sf. */
uint16_t uwb_dl_listen_skip(const struct uwb_dl *d, bool moving);

/* Both times from the beacon RX. */
bool uwb_dl_window_fits(uint32_t ka_tx_us, uint32_t blink_tx_us);

#endif
