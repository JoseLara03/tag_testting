#include "uwb_dl.h"
#include <errno.h>

void uwb_dl_init(struct uwb_dl *d)
{
    d->moving_sf = 1;
    d->static_sf = 25;
    d->act_seq = 0;
}

int uwb_dl_apply(struct uwb_dl *d, const struct uwb_config_set *c,
                 bool alert_active, uint8_t alert_epoch)
{
    if (c->moving_sf < 1 || c->moving_sf > c->static_sf ||
        c->static_sf > UWB_CFG_SF_MAX) {
        return -EINVAL;
    }
    d->moving_sf = c->moving_sf;
    d->static_sf = c->static_sf;

    int eff = UWB_DL_EFF_NONE;
    if (c->action != UWB_CFG_ACT_NONE) {
        bool fresh = (c->act_seq != d->act_seq);
        if (fresh) {
            if (c->action == UWB_CFG_ACT_CANCEL) {
                if (alert_active && c->action_arg == alert_epoch) {
                    eff = UWB_DL_EFF_CANCEL;
                }
            } else if (c->action == UWB_CFG_ACT_IDENTIFY) {
                eff = UWB_DL_EFF_IDENTIFY;
            }
        }
        d->act_seq = c->act_seq;
    }
    return eff;
}

uint16_t uwb_dl_listen_skip(const struct uwb_dl *d, bool moving)
{
    return moving ? d->moving_sf : d->static_sf;
}

bool uwb_dl_window_fits(uint32_t ka_tx_us, uint32_t blink_tx_us)
{
    return ka_tx_us + UWB_DL_WINDOW_US + UWB_DL_ARM_MARGIN_US <= blink_tx_us;
}
