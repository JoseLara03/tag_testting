#ifndef UWB_RADIO_OPS_H
#define UWB_RADIO_OPS_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "pos_solver.h"   /* struct pos_meas */

/* Blocking RX of one beacon; returns frame length or <0 on timeout. */
int  uwb_radio_rx_beacon(uint8_t *buf, size_t buf_len, uint32_t timeout_ms);
/* The full 40-bit DW3000 RX timestamp of the last frame uwb_radio_rx_beacon()
 * successfully received (dwt_readrxtimestamp(), raw ticks). Stashed at RX
 * time because the hardware register is overwritten by the NEXT RX -- a
 * caller that wants a specific frame's timestamp (the beacon's, to schedule a
 * DTU-deferred TX against) must read this immediately after the call that
 * received it and before any other uwb_radio_rx_beacon() call. Returns 0
 * before the first successful RX. */
uint64_t uwb_radio_last_rx_ts40(void);
/* TX one frame in CAP mini-slot `minislot` (Aloha), at the absolute instant
 * cap_start_ms + minislot * mini-slot; -ETIME (not sent) when that instant has
 * passed by more than UWB_CAP_TX_SLACK_MS. */
int  uwb_radio_tx_cap(const uint8_t *buf, size_t len, uint32_t cap_start_ms,
                      uint8_t minislot);
/* Run discovery; fill anchor coords/ids; return anchor count. */
int  uwb_radio_discover(struct pos_meas *out, size_t max);
/* Range the previously discovered anchors; fill ranges; return count. */
int  uwb_radio_sweep(struct pos_meas *out, size_t max);
/* Sleep until `wake_ms` (monotonic), interruptibly: returns true if the sleep
 * was cut short by uwb_net_runner_wake() (motion edge or HELP press). */
bool uwb_radio_sleep_until(uint32_t wake_ms);
/* Same, but NOT interruptible. Only for the CFP slot wait: that is a TDMA
 * deadline, and waking early would transmit outside the tag's own slot. */
void uwb_radio_sleep_until_strict(uint32_t wake_ms);
uint32_t uwb_radio_now_ms(void);

#endif /* UWB_RADIO_OPS_H */
