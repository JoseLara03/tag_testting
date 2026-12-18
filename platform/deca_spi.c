/*! ----------------------------------------------------------------------------
 * @file    deca_spi.c
 * @brief   SPI access functions — Zephyr RTOS port for nRF52833 tag
 *
 * SPI1 peripheral (SPIM1, 8 MHz max), CS on P0.11 (active low).
 *
 * Two implementations, selected by CONFIG_TAG_DW_SPI_POLLED (default y):
 *  - polled: register-level EasyDMA, busy wait, no semaphore (see below);
 *  - legacy: Zephyr spi_transceive() with a mutex (the original code).
 *
 * Copyright 2015 - 2021 (c) DecaWave Ltd, Dublin, Ireland.
 * All rights reserved.
 */

#include "deca_spi.h"
#include <zephyr/kernel.h>
#include <zephyr/devicetree.h>
#include <nrfx.h>
#include <hal/nrf_gpio.h>
#include <errno.h>
#include <string.h>

static const struct device *const spi_dev = DEVICE_DT_GET(DT_NODELABEL(spi1));

#ifdef CONFIG_TAG_MPOLL_TRACE
/* RTT diagnostic: readfromspi() calls whose transfer failed. The Decawave API
 * discards that return value, so a failed read leaves stale bytes in the
 * caller's buffer with no error anywhere else. */
volatile uint32_t deca_spi_read_errs;
#endif

#ifdef CONFIG_TAG_DW_SPI_POLLED
/*
 * Polled fast path.
 *
 * Why: bench 2026-12-18 showed ~77 us of fixed cost per DW3000 SPI
 * transaction through Zephyr's spi_transceive() (k_mutex, spi_context, nrfx
 * with a completion semaphore -> context switch / WFI wake, two-part buffers),
 * against ~10 us of clock for a short transfer at 8 MHz. RX handling does ~7
 * transactions per frame, so the RX->re-arm latency was 490-650 us.
 *
 * How: Zephyr's &spi1 stays in the DTS (pinctrl applies the SCK/MISO/MOSI PSEL
 * registers at boot) but its driver is never asked to transfer, so it never
 * touches the peripheral (it configures nrfx lazily, at the first transfer).
 * This file owns NRF_SPIM1 directly: ENABLE, FREQUENCY, one EasyDMA transfer
 * per phase, a busy wait on EVENTS_END, CS by GPIO.
 *
 * Concurrency:
 *  - threads serialise on spi_mutex (never taken from an ISR);
 *  - a transaction of at most POLL_SHORT_MAX bytes runs entirely under
 *    irq_lock() (~55 us at 8 MHz, ~100 us at 4 MHz), so the DW3000 GPIO ISR
 *    is deferred, not failed, if it fires meanwhile;
 *  - a longer one (CIA diagnostics, frame data) is split in POLL_CHUNK-byte
 *    DMA transfers with interrupts ENABLED and CS held low, guarded by
 *    `spi_busy`. A SPI call arriving (from the ISR) while it is set returns
 *    -EBUSY and counts in deca_spi_busy_drops. That needs a thread reading
 *    more than POLL_SHORT_MAX bytes with the DW3000 line unmasked, which the
 *    radio code avoids (wait_event() / the multi-poll mask the line while a
 *    thread talks to the chip).
 *  - EasyDMA cannot read flash: every TX byte goes through a stack buffer.
 *
 * nRF52833 SPIM1 max is 8 MHz (FREQUENCY M8), so "fast" is 8 MHz, not the
 * 32 MHz of SPIM3. Anomaly 58 (nRF52832 only) and 198 (SPIM3) do not apply.
 */
#define SPIM_REGS   ((NRF_SPIM_Type *)DT_REG_ADDR(DT_NODELABEL(spi1)))
#define CS_PIN_NUM  DT_GPIO_PIN_BY_IDX(DT_NODELABEL(spi1), cs_gpios, 0)
#define CS_PIN      NRF_GPIO_PIN_MAP(0, CS_PIN_NUM)
BUILD_ASSERT(DT_SAME_NODE(DT_GPIO_CTLR_BY_IDX(DT_NODELABEL(spi1), cs_gpios, 0),
                          DT_NODELABEL(gpio0)), "DW3000 CS must be on gpio0");
BUILD_ASSERT(DT_GPIO_FLAGS_BY_IDX(DT_NODELABEL(spi1), cs_gpios, 0) & GPIO_ACTIVE_LOW,
             "DW3000 CS is active low");

#define POLL_SHORT_MAX  48U     /* whole transaction under irq_lock */
#define POLL_CHUNK      32U     /* DMA chunk of a long transaction */
#define RAM_BASE        0x20000000UL
#define RAM_END         0x20020000UL

static K_MUTEX_DEFINE(spi_mutex);
static volatile bool spi_busy;
static uint32_t spim_freq = SPIM_FREQUENCY_FREQUENCY_M4;

volatile uint32_t deca_spi_busy_drops;

static inline bool in_ram(const void *p)
{
    return (uintptr_t)p >= RAM_BASE && (uintptr_t)p < RAM_END;
}

static inline void cs_low(void)  { nrf_gpio_pin_clear(CS_PIN); }
static inline void cs_high(void) { nrf_gpio_pin_set(CS_PIN); }

/* One EasyDMA transfer, polled. When rxn > txn the SPIM clocks out ORC (0). */
static int spim_xfer(const uint8_t *tx, uint32_t txn, uint8_t *rx, uint32_t rxn)
{
    NRF_SPIM_Type *s = SPIM_REGS;
    uint32_t n = txn > rxn ? txn : rxn;
    uint32_t guard = 4000U + 100U * n;

    if (txn) { s->TXD.PTR = (uint32_t)tx; }
    s->TXD.MAXCNT = txn;
    if (rxn) { s->RXD.PTR = (uint32_t)rx; }
    s->RXD.MAXCNT = rxn;
    s->EVENTS_END = 0;
    s->TASKS_START = 1;
    while (!s->EVENTS_END) {
        if (--guard == 0U) {
            s->EVENTS_STOPPED = 0;
            s->TASKS_STOP = 1;
            for (uint32_t i = 0; i < 2000U && !s->EVENTS_STOPPED; i++) { }
            return -ETIMEDOUT;
        }
    }
    return 0;
}

void dwm3001c_spi_init(void)
{
    __ASSERT(device_is_ready(spi_dev), "SPI1 device not ready");
    (void)spi_dev;
    NRF_SPIM_Type *s = SPIM_REGS;

    nrf_gpio_cfg_output(CS_PIN);
    cs_high();
    s->ENABLE = SPIM_ENABLE_ENABLE_Disabled;
    s->INTENCLR = 0xFFFFFFFFUL;
    s->CONFIG = 0;                       /* MSB first, CPOL 0, CPHA 0 */
    s->ORC = 0;
    s->TXD.LIST = 0;
    s->RXD.LIST = 0;
    spim_freq = SPIM_FREQUENCY_FREQUENCY_M4;
    s->FREQUENCY = spim_freq;
    s->ENABLE = SPIM_ENABLE_ENABLE_Enabled;
}

void port_set_dw_ic_spi_slowrate(void)
{
    spim_freq = SPIM_FREQUENCY_FREQUENCY_M4;
}

void port_set_dw_ic_spi_fastrate(void)
{
    spim_freq = SPIM_FREQUENCY_FREQUENCY_M8;
}

/* Take the bus. Thread: mutex. Always: busy flag test-and-set under irq_lock. */
static int bus_take(bool *threaded)
{
    *threaded = !k_is_in_isr();
    if (*threaded) {
        k_mutex_lock(&spi_mutex, K_FOREVER);
    }
    unsigned int key = irq_lock();
    if (spi_busy) {
        irq_unlock(key);
        deca_spi_busy_drops++;
        if (*threaded) { k_mutex_unlock(&spi_mutex); }
        return -EBUSY;
    }
    spi_busy = true;
    SPIM_REGS->FREQUENCY = spim_freq;
    irq_unlock(key);
    return 0;
}

static void bus_give(bool threaded)
{
    spi_busy = false;
    if (threaded) { k_mutex_unlock(&spi_mutex); }
}

static int do_write(uint16_t hl, const uint8_t *hdr, uint16_t bl, const uint8_t *body,
                    bool has_crc, uint8_t crc)
{
    uint32_t total = (uint32_t)hl + bl + (has_crc ? 1U : 0U);
    uint8_t tmp[POLL_SHORT_MAX];
    bool thr;
    int ret;

    if (hl > DECA_MAX_SPI_HEADER_LENGTH) {
        return -EINVAL;
    }
    if (total == 0U) {
        return 0;
    }
    ret = bus_take(&thr);
    if (ret) {
        return ret;
    }

    if (total <= POLL_SHORT_MAX) {
        memcpy(tmp, hdr, hl);
        memcpy(tmp + hl, body, bl);
        if (has_crc) { tmp[hl + bl] = crc; }
        unsigned int key = irq_lock();
        cs_low();
        ret = spim_xfer(tmp, total, NULL, 0);
        cs_high();
        irq_unlock(key);
    } else {
        cs_low();
        memcpy(tmp, hdr, hl);
        ret = hl ? spim_xfer(tmp, hl, NULL, 0) : 0;
        for (uint32_t off = 0; ret == 0 && off < bl; ) {
            uint32_t n = bl - off;
            const uint8_t *src = body + off;
            if (n > POLL_CHUNK) { n = POLL_CHUNK; }
            if (!in_ram(src)) {
                memcpy(tmp, src, n);
                src = tmp;
            }
            ret = spim_xfer(src, n, NULL, 0);
            off += n;
        }
        if (ret == 0 && has_crc) {
            tmp[0] = crc;
            ret = spim_xfer(tmp, 1, NULL, 0);
        }
        cs_high();
    }
    bus_give(thr);
    return ret;
}

int writetospi(uint16_t headerLength, const uint8_t *headerBuffer,
               uint16_t bodyLength, const uint8_t *bodyBuffer)
{
    return do_write(headerLength, headerBuffer, bodyLength, bodyBuffer, false, 0);
}

int readfromspi(uint16_t headerLength, uint8_t *headerBuffer,
                uint16_t readLength, uint8_t *readBuffer)
{
    uint8_t tmp[DECA_MAX_SPI_HEADER_LENGTH];
    bool thr;
    int ret;

    if (headerLength > sizeof(tmp) || (readLength && !in_ram(readBuffer))) {
        return -EINVAL;
    }
    ret = bus_take(&thr);
    if (ret) {
#ifdef CONFIG_TAG_MPOLL_TRACE
        deca_spi_read_errs++;
#endif
        return ret;
    }
    memcpy(tmp, headerBuffer, headerLength);

    if ((uint32_t)headerLength + readLength <= POLL_SHORT_MAX) {
        unsigned int key = irq_lock();
        cs_low();
        ret = headerLength ? spim_xfer(tmp, headerLength, NULL, 0) : 0;
        if (ret == 0 && readLength) {
            ret = spim_xfer(NULL, 0, readBuffer, readLength);
        }
        cs_high();
        irq_unlock(key);
    } else {
        cs_low();
        ret = headerLength ? spim_xfer(tmp, headerLength, NULL, 0) : 0;
        for (uint32_t off = 0; ret == 0 && off < readLength; ) {
            uint32_t n = readLength - off;
            if (n > POLL_CHUNK) { n = POLL_CHUNK; }
            ret = spim_xfer(NULL, 0, readBuffer + off, n);
            off += n;
        }
        cs_high();
    }
    bus_give(thr);
#ifdef CONFIG_TAG_MPOLL_TRACE
    if (ret != 0) {
        deca_spi_read_errs++;
    }
#endif
    return ret;
}

int writetospiwithcrc(uint16_t headerLength, const uint8_t *headerBuffer,
                      uint16_t bodyLength, const uint8_t *bodyBuffer, uint8_t crc8)
{
#ifdef DWT_ENABLE_CRC
    return do_write(headerLength, headerBuffer, bodyLength, bodyBuffer, true, crc8);
#else
    (void)headerLength; (void)headerBuffer; (void)bodyLength; (void)bodyBuffer; (void)crc8;
    return 0;
#endif
}

#else /* !CONFIG_TAG_DW_SPI_POLLED: original Zephyr spi_transceive() path */

/*
 * nRF52833 SPIM1 supports discrete frequencies up to 8 MHz (the 32 MHz figure
 * only exists on SPIM3; the driver clamps it).
 */
#define DW3000_SPI_SLOW_HZ   4000000U
#define DW3000_SPI_FAST_HZ  32000000U

/*
 * CS is described in the board DTS as:
 *   cs-gpios = <&gpio0 11 GPIO_ACTIVE_LOW>;
 * The Zephyr SPI driver asserts/deasserts CS automatically around each transfer.
 */
static const struct spi_config spi_cfg_slow = {
    .frequency = DW3000_SPI_SLOW_HZ,
    .operation = SPI_OP_MODE_MASTER | SPI_WORD_SET(8) | SPI_TRANSFER_MSB,
    .cs = {
        .gpio  = GPIO_DT_SPEC_GET_BY_IDX(DT_NODELABEL(spi1), cs_gpios, 0),
        .delay = 0U,
    },
};

static const struct spi_config spi_cfg_fast = {
    .frequency = DW3000_SPI_FAST_HZ,
    .operation = SPI_OP_MODE_MASTER | SPI_WORD_SET(8) | SPI_TRANSFER_MSB,
    .cs = {
        .gpio  = GPIO_DT_SPEC_GET_BY_IDX(DT_NODELABEL(spi1), cs_gpios, 0),
        .delay = 0U,
    },
};

static const struct spi_config *current_cfg = &spi_cfg_slow;

static K_MUTEX_DEFINE(spi_mutex);

/*
 * Receive discard buffer for the header phase of a read transaction.
 * Sized to the maximum header length; not accessed outside this file.
 * Must be static (nRF SPIM uses EasyDMA — stack memory is not safe).
 */
static uint8_t rx_dummy[DECA_MAX_SPI_HEADER_LENGTH];

void dwm3001c_spi_init(void)
{
    __ASSERT(device_is_ready(spi_dev), "SPI1 device not ready");
    current_cfg = &spi_cfg_slow;
}

void port_set_dw_ic_spi_slowrate(void)
{
    current_cfg = &spi_cfg_slow;
}

void port_set_dw_ic_spi_fastrate(void)
{
    current_cfg = &spi_cfg_fast;
}

int writetospi(uint16_t headerLength, const uint8_t *headerBuffer,
               uint16_t bodyLength, const uint8_t *bodyBuffer)
{
    int ret;
    struct spi_buf tx_bufs[] = {
        { .buf = (void *)headerBuffer, .len = headerLength },
        { .buf = (void *)bodyBuffer,   .len = bodyLength   },
    };
    const struct spi_buf_set tx = {
        .buffers = tx_bufs,
        .count   = ARRAY_SIZE(tx_bufs),
    };

    k_mutex_lock(&spi_mutex, K_FOREVER);
    ret = spi_write(spi_dev, current_cfg, &tx);
    k_mutex_unlock(&spi_mutex);

    return ret;
}

int readfromspi(uint16_t headerLength, uint8_t *headerBuffer,
                uint16_t readLength, uint8_t *readBuffer)
{
    int ret;

    /* rx_dummy is DECA_MAX_SPI_HEADER_LENGTH (3) bytes and is the DMA
     * destination for the header phase. A longer header would have SPIM's
     * EasyDMA write past it into whatever BSS follows. Refuse instead. */
    if (headerLength > sizeof(rx_dummy)) {
        return -EINVAL;
    }

    struct spi_buf tx_bufs[] = {
        { .buf = headerBuffer, .len = headerLength },
        { .buf = NULL,         .len = readLength   },
    };
    struct spi_buf rx_bufs[] = {
        { .buf = rx_dummy,   .len = headerLength },
        { .buf = readBuffer, .len = readLength   },
    };
    const struct spi_buf_set tx = {
        .buffers = tx_bufs,
        .count   = ARRAY_SIZE(tx_bufs),
    };
    const struct spi_buf_set rx = {
        .buffers = rx_bufs,
        .count   = ARRAY_SIZE(rx_bufs),
    };

    k_mutex_lock(&spi_mutex, K_FOREVER);
    ret = spi_transceive(spi_dev, current_cfg, &tx, &rx);
    k_mutex_unlock(&spi_mutex);
#ifdef CONFIG_TAG_MPOLL_TRACE
    if (ret != 0) {
        deca_spi_read_errs++;     /* RTT diagnostic: a read that failed (e.g. in ISR) */
    }
#endif

    return ret;
}

int writetospiwithcrc(uint16_t headerLength, const uint8_t *headerBuffer,
                      uint16_t bodyLength, const uint8_t *bodyBuffer, uint8_t crc8)
{
#ifdef DWT_ENABLE_CRC
    int ret;
    struct spi_buf tx_bufs[] = {
        { .buf = (void *)headerBuffer, .len = headerLength },
        { .buf = (void *)bodyBuffer,   .len = bodyLength   },
        { .buf = &crc8,                .len = 1U           },
    };
    const struct spi_buf_set tx = {
        .buffers = tx_bufs,
        .count   = ARRAY_SIZE(tx_bufs),
    };

    k_mutex_lock(&spi_mutex, K_FOREVER);
    ret = spi_write(spi_dev, current_cfg, &tx);
    k_mutex_unlock(&spi_mutex);

    return ret;
#else
    return 0;
#endif
}

#endif /* CONFIG_TAG_DW_SPI_POLLED */
