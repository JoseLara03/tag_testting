/*
 * rtt_cmd.c -- bench-only command input over SEGGER RTT (CONFIG_TAG_MPOLL_TRACE).
 *
 * The tag's only command channel is BLE NUS, which needs a button press to
 * advertise and a BLE central next to it. On the bench the tag is already on a
 * J-Link for the RTT log, so this thread reads RTT down-buffer 0 line by line
 * and feeds each line to the same handler NUS uses (tag_cmd_on_rx via
 * ble_log_inject()). The replies come back on the RTT log because
 * ble_log_send_raw() mirrors every NUS string there in this build.
 *
 * Not compiled into production. The handler normally runs on the BT RX thread;
 * here it runs on this thread, which is fine for the bench commands (they only
 * read or set counters and knobs).
 */
#include <string.h>
#include <zephyr/kernel.h>
#include <SEGGER_RTT.h>
#include "ble_log.h"

#define RTT_CMD_MAX 32

static void rtt_cmd_fn(void *a, void *b, void *c)
{
    ARG_UNUSED(a);
    ARG_UNUSED(b);
    ARG_UNUSED(c);
    char line[RTT_CMD_MAX];
    size_t n = 0;

    for (;;) {
        char ch;
        unsigned got = SEGGER_RTT_Read(0, &ch, 1);

        if (got == 0) {
            k_msleep(20);
            continue;
        }
        if (ch == '\r') {
            continue;
        }
        if (ch == '\n') {
            if (n > 0) {
                ble_log_inject((const uint8_t *)line, (uint16_t)n);
            }
            n = 0;
            continue;
        }
        if (n < sizeof(line)) {
            line[n++] = ch;
        }
    }
}

K_THREAD_DEFINE(rtt_cmd_tid, 2048, rtt_cmd_fn, NULL, NULL, NULL,
                K_LOWEST_APPLICATION_THREAD_PRIO, 0, 1000);
