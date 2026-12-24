/*
 * SPDX-FileCopyrightText: 2026 gm0ney
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Portable MCP2517FD / MCP2518FD core: SPI framing with CRC, chip setup,
 * transmit and receive FIFOs, and interrupt servicing. No RTOS, no ESP-IDF:
 * the caller provides an SPI transfer function and serialises every call
 * (one owner at a time). esp_twai_mcp251xfd.c wraps this core in the
 * ESP-IDF TWAI node interface; the host tests drive it against a simulated
 * chip.
 */

#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Error codes (negative errno style, kept local so the core needs no libc
 * errno values that differ between hosts). */
#define MCP_OK 0
#define MCP_EIO (-5)     /* SPI failure or CRC still bad after retries */
#define MCP_EINVAL (-22) /* bad argument or unsupported setting */
#define MCP_ENOSPC (-28) /* transmit FIFO full */
#define MCP_ETIMEDOUT (-110)
#define MCP_ENODEV (-19) /* chip did not answer as an MCP251xFD */

#define MCP_CRC_READ_RETRIES 3
#define MCP_MAX_PAYLOAD 64
/* Received objects fetched by one SPI read, at most. */
#define MCP_RX_BATCH_BYTES 512
/* Transmit FIFO, at most: 16 classic objects or 8 FD ones. */
#define MCP_TX_RAM_BYTES (8 * (8 + MCP_MAX_PAYLOAD))
#define MCP_SPI_BUF_SIZE (3 + MCP_RX_BATCH_BYTES + 2 + 3) /* whole words */

typedef struct {
    /* Full-duplex transfer of len bytes under one chip-select assertion.
     * Return 0 on success. */
    int (*xfer)(void *user, const uint8_t *tx, uint8_t *rx, size_t len);
    void (*delay_us)(void *user, uint32_t us);
    void *user;
} mcp_io_t;

typedef struct {
    uint16_t brp;   /* 1..256 */
    uint16_t tseg1; /* PROP + PHASE1, in time quanta */
    uint8_t tseg2;
    uint8_t sjw;
} mcp_timing_t;

typedef struct {
    uint32_t id;
    uint8_t dlc;
    uint8_t len; /* payload bytes, derived from dlc */
    bool ide, rtr, fdf, brs, esi;
    uint32_t timestamp; /* receive only: time base counter, microseconds */
    uint8_t data[MCP_MAX_PAYLOAD];
} mcp_frame_t;

typedef enum {
    MCP_STATE_ACTIVE,
    MCP_STATE_WARNING,
    MCP_STATE_PASSIVE,
    MCP_STATE_BUS_OFF,
} mcp_state_t;

/* Bus error flags reported through on_bus_error. */
enum {
    MCP_BERR_BIT = 1 << 0,
    MCP_BERR_FORM = 1 << 1,
    MCP_BERR_STUFF = 1 << 2,
    MCP_BERR_ACK = 1 << 3,
    MCP_BERR_CRC = 1 << 4,
    MCP_BERR_ARB_LOST = 1 << 5,
};

typedef struct {
    void (*on_rx)(void *arg, const mcp_frame_t *frame);
    /* seq is the value mcp_tx_push() returned for the frame. */
    void (*on_tx_done)(void *arg, uint32_t seq, bool ok);
    void (*on_state)(void *arg, mcp_state_t old_state, mcp_state_t new_state);
    void (*on_bus_error)(void *arg, uint32_t berr_flags);
} mcp_events_t;

typedef struct {
    uint32_t osc_hz; /* crystal; 40 MHz or 20 MHz, PLL not used */
    bool fd;         /* 64-byte payload FIFOs and MIXED mode */
    mcp_timing_t nominal;
    mcp_timing_t data;  /* ignored unless fd */
    int fail_retry_cnt; /* -1 unlimited, 0 one shot, >0 three attempts */
} mcp_config_t;

typedef struct {
    uint32_t crc_retries;    /* READ_CRC responses that failed and retried */
    uint32_t crc_failures;   /* reads that failed after all retries */
    uint32_t write_crc_errs; /* chip reported a CRC error on our write */
    uint32_t rx_frames;
    uint32_t rx_overflows;    /* RXOVIF: chip dropped a frame */
    uint32_t rx_tail_resyncs; /* RX user address not where we expected */
    uint32_t tx_frames;
    uint32_t tef_stale;       /* TEF object not yet written (erratum) */
    uint32_t tef_resyncs;     /* TEF sequence jumped */
    uint32_t uinc_retries;    /* a WRITE_SAFE UINC was dropped, sent again */
    uint32_t ecc_sec;         /* damaged RAM words: single-bit only */
    uint32_t ecc_ded;         /* damaged RAM words: more than one bit */
    uint32_t rx_ecc_dropped;  /* received frames lost to a damaged word */
    uint32_t tx_ecc_repairs;  /* frames to send that were written again */
    uint32_t tx_ecc_failures; /* gave up: the same frame kept failing */
    uint32_t serr;            /* system error (MAB under/overflow) */
    uint32_t mode_restores;   /* mode changed behind our back, put back */
    uint32_t bus_errors;
} mcp_stats_t;

typedef struct {
    mcp_io_t io;
    mcp_config_t cfg;

    /* RAM layout, from mcp_configure(). Offsets are from MCP_RAM_START. */
    uint8_t tef_depth, tx_depth, rx_depth;
    uint8_t tx_item, rx_item;
    uint16_t tef_base, tx_base, rx_base;

    uint8_t target_mode; /* mode the chip should be in while started */
    bool started;
    bool parked; /* bus-off: held in CONFIG mode until mcp_recover() */
    mcp_state_t state;

    uint32_t tx_seq_next;  /* sequence number for the next pushed frame */
    uint32_t tef_seq_next; /* sequence number the next TEF object must carry */
    uint8_t tx_inflight;   /* frames in the chip's TX FIFO */
    uint8_t tx_head;       /* index of the next TX slot we expect to fill */
    uint8_t rx_tail;       /* index of the next RX object we expect to read */
    uint8_t rx_released;   /* UINCs sent since the user address was checked */
    uint8_t tef_tail;
    uint8_t tef_stall;      /* consecutive stale TEF reads */
    uint16_t tx_damaged;    /* by slot: may have been sent with a bad word */
    uint32_t tx_ecc_seq;    /* the frame repaired last */
    uint8_t tx_ecc_repeats; /* and how often in a row */
    bool tx_ecc_giveup;

    mcp_stats_t stats;

    /* Word aligned for SPI DMA. */
    uint8_t txbuf[MCP_SPI_BUF_SIZE] __attribute__((aligned(4)));
    uint8_t rxbuf[MCP_SPI_BUF_SIZE] __attribute__((aligned(4)));
    uint8_t rxobjs[MCP_RX_BATCH_BYTES];
    uint8_t txobjs[MCP_TX_RAM_BYTES]; /* copy of the TX FIFO, for repairs */
} mcp_dev_t;

/* Sequence numbers are carried in a 7-bit field; the driver's own counters
 * wrap at the same modulus. */
#define MCP_SEQ_MASK 0x7f

uint16_t mcp_crc16(uint16_t crc, const uint8_t *data, size_t len);

/* Register access. Reads use READ_CRC and retry; writes use WRITE_CRC. */
int mcp_read(mcp_dev_t *dev, uint16_t addr, void *out, size_t len);
int mcp_write(mcp_dev_t *dev, uint16_t addr, const void *in, size_t len);
int mcp_read_u32(mcp_dev_t *dev, uint16_t addr, uint32_t *val);
int mcp_write_u32(mcp_dev_t *dev, uint16_t addr, uint32_t val);
int mcp_write_u8(mcp_dev_t *dev, uint16_t addr, uint8_t val);

/* Bit timing. sp_permill 0 picks 800 (nominal) or 750/800 (data). */
int mcp_calc_nominal(uint32_t osc_hz, uint32_t bitrate, uint16_t sp_permill,
                     mcp_timing_t *out);
int mcp_calc_data(uint32_t osc_hz, uint32_t bitrate, uint16_t sp_permill,
                  mcp_timing_t *out);

/* Reset the chip and confirm it is an MCP251xFD in configuration mode.
 * devid_out may be NULL. */
int mcp_reset(mcp_dev_t *dev, uint32_t *devid_out);

/* Configure from reset: oscillator, ECC and RAM, CON, timing, FIFOs, the
 * accept-all filter and interrupt enables. Leaves the chip in CONFIG mode. */
int mcp_configure(mcp_dev_t *dev, const mcp_config_t *cfg);

/* Rewrite bit timing; only valid in CONFIG mode (not started). */
int mcp_set_timing(mcp_dev_t *dev, const mcp_timing_t *nominal,
                   const mcp_timing_t *data);

/* Request a mode and wait until OPMOD reports it. */
int mcp_set_mode(mcp_dev_t *dev, uint8_t mode);

/* Start in target_mode (MCP_MODE_*), or stop (CONFIG mode). Stopping resets
 * the TX FIFO and reports every frame still in it through on_tx_done(false).
 */
int mcp_start(mcp_dev_t *dev, uint8_t target_mode);
int mcp_stop(mcp_dev_t *dev, const mcp_events_t *ev, void *arg);

/* Recover from bus-off: the driver parks a bus-off chip in CONFIG mode so it
 * does not rejoin on its own; this puts it back in target_mode. */
int mcp_recover(mcp_dev_t *dev, const mcp_events_t *ev, void *arg);

/* Queue one frame in the chip's TX FIFO. Returns MCP_ENOSPC if full. */
int mcp_tx_push(mcp_dev_t *dev, const mcp_frame_t *frame, uint32_t *seq_out);

/* Filter m: accept frames whose ID matches id under mask. mask 0 accepts
 * every frame, standard and extended. */
int mcp_set_filter(mcp_dev_t *dev, uint8_t m, uint32_t id, uint32_t mask,
                   bool ext, bool enable);

/* One pass over the interrupt sources. Returns 1 if anything was pending,
 * 0 if INT was idle, negative on SPI failure. Call until it returns 0 or
 * the INT pin goes high. */
int mcp_service(mcp_dev_t *dev, const mcp_events_t *ev, void *arg);

int mcp_get_trec(mcp_dev_t *dev, mcp_state_t *state, uint8_t *tec,
                 uint8_t *rec);

uint8_t mcp_dlc_to_len(uint8_t dlc);
int mcp_len_to_dlc(uint8_t len);

#ifdef __cplusplus
}
#endif
