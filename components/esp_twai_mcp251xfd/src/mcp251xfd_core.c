/*
 * SPDX-FileCopyrightText: 2026 gm0ney
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Portable MCP2517FD / MCP2518FD core. The chip handling follows the Zephyr
 * can_mcp251xfd driver (Apache-2.0) and the errata handling documented in
 * Microchip DS80000789 (MCP2518FD) and DS80000792 (MCP2517FD), as also
 * worked around by the Linux mcp251xfd driver. Departures from Zephyr:
 *
 *  - Every register and RAM read uses READ_CRC and retries on a mismatch;
 *    every write uses WRITE_CRC, or WRITE_SAFE for single bytes, so a
 *    corrupted byte on MOSI is refused by the chip instead of executed.
 *  - Transmit objects are written, then the chip's CRC error flag is
 *    checked before the frame is released with UINC|TXREQ: a frame damaged
 *    on the wire is rewritten, never sent.
 *  - A TX FIFO (not the priority-ordered TXQ) keeps frames in the order they
 *    were queued. Each frame carries a running sequence number that comes
 *    back in its transmit event, which detects stale TEF objects.
 *  - FIFOCI is never used (erratum: it can be wrong). A receive batch is
 *    sized from the half-full flag instead, starts at the user address,
 *    which the driver checks against its own tail index, and ends at any
 *    object whose timestamp runs backwards.
 *  - ECC is enabled with single and double error interrupts. The single
 *    error correction is not reliable (erratum), so both mean the word is
 *    damaged: a receive object is dropped, a transmit object is written
 *    again from the driver's copy.
 *  - A bus-off chip is parked in configuration mode (the MCP251xFD would
 *    otherwise rejoin by itself) until the caller asks to recover.
 */

#include "mcp251xfd_core.h"

#include <string.h>

#include "mcp251xfd_regs.h"

/* Largest data payload of one SPI transaction. The CRC length byte counts
 * words in RAM but bytes in registers. */
#define MCP_XFER_MAX_RAM MCP_RX_BATCH_BYTES
#define MCP_XFER_MAX_REG 128U

#define MCP_MODE_POLL_TRIES 200
#define MCP_MODE_POLL_US 1000
#define MCP_RESET_DELAY_US 5000
#define MCP_RESET_POLL_TRIES 100
#define MCP_FRESET_POLL_TRIES 20
#define MCP_TX_WRITE_TRIES 3
#define MCP_TEF_STALL_LIMIT 3
#define MCP_ECC_READ_TRIES 3
#define MCP_TX_ECC_LIMIT 3 /* repairs of one frame before giving it up */

#define MCP_FIFO_TX 1
#define MCP_FIFO_RX 2

/* ------------------------------------------------------------------ */
/* Helpers                                                             */
/* ------------------------------------------------------------------ */

static const uint8_t dlc_len[16] = {0, 1,  2,  3,  4,  5,  6,  7,
                                    8, 12, 16, 20, 24, 32, 48, 64};

uint8_t mcp_dlc_to_len(uint8_t dlc) { return dlc_len[dlc & 0x0f]; }

int mcp_len_to_dlc(uint8_t len) {
    for (int dlc = 0; dlc < 16; dlc++) {
        if (dlc_len[dlc] == len) {
            return dlc;
        }
    }
    return MCP_EINVAL;
}

static inline uint32_t get_le32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) |
           ((uint32_t)p[3] << 24);
}

static inline void put_le32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
    p[2] = (uint8_t)(v >> 16);
    p[3] = (uint8_t)(v >> 24);
}

static inline bool addr_in_ram(uint16_t addr) {
    return addr >= MCP_RAM_START && addr < MCP_RAM_START + MCP_RAM_SIZE;
}

static inline void delay_us(mcp_dev_t *dev, uint32_t us) {
    if (dev->io.delay_us) {
        dev->io.delay_us(dev->io.user, us);
    }
}

/* One nibble at a time: the CRC runs over every byte on the SPI bus. */
uint16_t mcp_crc16(uint16_t crc, const uint8_t *data, size_t len) {
    static const uint16_t table[16] = {
        0x0000, 0x8005, 0x800f, 0x000a, 0x801b, 0x001e, 0x0014, 0x8011,
        0x8033, 0x0036, 0x003c, 0x8039, 0x0028, 0x802d, 0x8027, 0x0022};
    while (len--) {
        uint8_t b = *data++;
        crc = (uint16_t)((crc << 4) ^ table[(crc >> 12) ^ (b >> 4)]);
        crc = (uint16_t)((crc << 4) ^ table[(crc >> 12) ^ (b & 0x0f)]);
    }
    return crc;
}

static void put_cmd(uint8_t *buf, uint16_t instr, uint16_t addr) {
    uint16_t cmd = instr | (addr & MCP_SPI_ADDR_MASK);
    buf[0] = (uint8_t)(cmd >> 8);
    buf[1] = (uint8_t)cmd;
}

/* ------------------------------------------------------------------ */
/* SPI framing                                                         */
/* ------------------------------------------------------------------ */

/* The length byte of READ_CRC / WRITE_CRC counts bytes for registers but
 * 32-bit words for message RAM (Linux mcp251xfd, MCP251xFD data sheets). */
static uint8_t crc_len_field(uint16_t addr, size_t len) {
    return (uint8_t)(addr_in_ram(addr) ? len / 4 : len);
}

static int read_chunk(mcp_dev_t *dev, uint16_t addr, uint8_t *out, size_t len) {
    size_t total = 3 + len + 2;
    for (int attempt = 0; attempt < MCP_CRC_READ_RETRIES; attempt++) {
        memset(dev->txbuf, 0, total);
        put_cmd(dev->txbuf, MCP_SPI_READ_CRC, addr);
        dev->txbuf[2] = crc_len_field(addr, len);
        if (dev->io.xfer(dev->io.user, dev->txbuf, dev->rxbuf, total) == 0) {
            uint16_t crc = mcp_crc16(MCP_CRC_SEED, dev->txbuf, 3);
            crc = mcp_crc16(crc, &dev->rxbuf[3], len + 2);
            if (crc == 0) {
                memcpy(out, &dev->rxbuf[3], len);
                return MCP_OK;
            }
        }
        dev->stats.crc_retries++;
    }
    dev->stats.crc_failures++;
    return MCP_EIO;
}

int mcp_read(mcp_dev_t *dev, uint16_t addr, void *out, size_t len) {
    const size_t max = addr_in_ram(addr) ? MCP_XFER_MAX_RAM : MCP_XFER_MAX_REG;
    uint8_t *p = out;
    if (addr_in_ram(addr) && ((addr | len) & 3)) {
        return MCP_EINVAL;
    }
    while (len) {
        size_t n = len > max ? max : len;
        int ret = read_chunk(dev, addr, p, n);
        if (ret) {
            return ret;
        }
        addr += n;
        p += n;
        len -= n;
    }
    return MCP_OK;
}

static int write_safe_u8(mcp_dev_t *dev, uint16_t addr, uint8_t val) {
    put_cmd(dev->txbuf, MCP_SPI_WRITE_SAFE, addr);
    dev->txbuf[2] = val;
    uint16_t crc = mcp_crc16(MCP_CRC_SEED, dev->txbuf, 3);
    dev->txbuf[3] = (uint8_t)(crc >> 8);
    dev->txbuf[4] = (uint8_t)crc;
    return dev->io.xfer(dev->io.user, dev->txbuf, dev->rxbuf, 5) ? MCP_EIO
                                                                 : MCP_OK;
}

static int write_chunk(mcp_dev_t *dev, uint16_t addr, const uint8_t *in,
                       size_t len) {
    put_cmd(dev->txbuf, MCP_SPI_WRITE_CRC, addr);
    dev->txbuf[2] = crc_len_field(addr, len);
    memcpy(&dev->txbuf[3], in, len);
    uint16_t crc = mcp_crc16(MCP_CRC_SEED, dev->txbuf, 3 + len);
    dev->txbuf[3 + len] = (uint8_t)(crc >> 8);
    dev->txbuf[4 + len] = (uint8_t)crc;
    return dev->io.xfer(dev->io.user, dev->txbuf, dev->rxbuf, len + 5) ? MCP_EIO
                                                                       : MCP_OK;
}

int mcp_write(mcp_dev_t *dev, uint16_t addr, const void *in, size_t len) {
    const size_t max = addr_in_ram(addr) ? MCP_XFER_MAX_RAM : MCP_XFER_MAX_REG;
    const uint8_t *p = in;
    if (addr_in_ram(addr) && ((addr | len) & 3)) {
        return MCP_EINVAL;
    }
    if (len == 1) {
        return write_safe_u8(dev, addr, *p);
    }
    while (len) {
        size_t n = len > max ? max : len;
        int ret = write_chunk(dev, addr, p, n);
        if (ret) {
            return ret;
        }
        addr += n;
        p += n;
        len -= n;
    }
    return MCP_OK;
}

int mcp_read_u32(mcp_dev_t *dev, uint16_t addr, uint32_t *val) {
    uint8_t b[4];
    int ret = mcp_read(dev, addr, b, 4);
    if (ret == MCP_OK) {
        *val = get_le32(b);
    }
    return ret;
}

int mcp_write_u32(mcp_dev_t *dev, uint16_t addr, uint32_t val) {
    uint8_t b[4];
    put_le32(b, val);
    return mcp_write(dev, addr, b, 4);
}

int mcp_write_u8(mcp_dev_t *dev, uint16_t addr, uint8_t val) {
    return write_safe_u8(dev, addr, val);
}

/* Returns MCP_EIO (and clears the flags) if the chip saw a CRC or length
 * error on one of our writes since the last check. */
static int take_write_errors(mcp_dev_t *dev) {
    uint32_t crc;
    int ret = mcp_read_u32(dev, MCP_REG_CRC, &crc);
    if (ret) {
        return ret;
    }
    if (crc & MCP_CRC_IF_MASK) {
        dev->stats.write_crc_errs++;
        mcp_write_u8(dev, MCP_REG_CRC_B2, 0);
        return MCP_EIO;
    }
    return MCP_OK;
}

/* ------------------------------------------------------------------ */
/* Bit timing                                                          */
/* ------------------------------------------------------------------ */

static int calc_timing(uint32_t osc_hz, uint32_t bitrate, uint16_t sp_permill,
                       uint16_t tseg1_max, uint16_t tseg2_max, uint16_t sjw_max,
                       mcp_timing_t *out) {
    if (bitrate == 0 || osc_hz == 0 || sp_permill >= 1000) {
        return MCP_EINVAL;
    }
    uint32_t tq_max = 1u + tseg1_max + tseg2_max;
    for (uint32_t brp = 1; brp <= 256; brp++) {
        uint64_t div = (uint64_t)brp * bitrate;
        if (osc_hz % div) {
            continue;
        }
        uint32_t tq = (uint32_t)(osc_hz / div);
        if (tq > tq_max) {
            continue;
        }
        if (tq < 4) {
            break; /* larger prescalers only give fewer quanta */
        }
        uint32_t sample = (tq * sp_permill + 500) / 1000;
        uint32_t tseg2 = tq - sample;
        if (tseg2 < 1) {
            tseg2 = 1;
        }
        uint32_t tseg1 = tq - 1 - tseg2;
        if (tseg1 < 1 || tseg1 > tseg1_max || tseg2 > tseg2_max) {
            continue;
        }
        out->brp = (uint16_t)brp;
        out->tseg1 = (uint16_t)tseg1;
        out->tseg2 = (uint8_t)tseg2;
        out->sjw = (uint8_t)(tseg2 < sjw_max ? tseg2 : sjw_max);
        return MCP_OK;
    }
    return MCP_EINVAL;
}

int mcp_calc_nominal(uint32_t osc_hz, uint32_t bitrate, uint16_t sp_permill,
                     mcp_timing_t *out) {
    return calc_timing(osc_hz, bitrate, sp_permill ? sp_permill : 800, 256, 128,
                       128, out);
}

int mcp_calc_data(uint32_t osc_hz, uint32_t bitrate, uint16_t sp_permill,
                  mcp_timing_t *out) {
    if (!sp_permill) {
        sp_permill = bitrate > 4000000 ? 750 : 800;
    }
    return calc_timing(osc_hz, bitrate, sp_permill, 32, 16, 16, out);
}

static bool timing_valid(const mcp_timing_t *t, uint16_t tseg1_max,
                         uint16_t tseg2_max, uint16_t sjw_max) {
    return t->brp >= 1 && t->brp <= 256 && t->tseg1 >= 1 &&
           t->tseg1 <= tseg1_max && t->tseg2 >= 1 && t->tseg2 <= tseg2_max &&
           t->sjw >= 1 && t->sjw <= sjw_max && t->sjw <= t->tseg2;
}

static uint32_t nbtcfg_value(const mcp_timing_t *t) {
    return MCP_FIELD_PREP(MCP_NBTCFG_BRP_MASK, t->brp - 1) |
           MCP_FIELD_PREP(MCP_NBTCFG_TSEG1_MASK, t->tseg1 - 1) |
           MCP_FIELD_PREP(MCP_NBTCFG_TSEG2_MASK, t->tseg2 - 1) |
           MCP_FIELD_PREP(MCP_NBTCFG_SJW_MASK, t->sjw - 1);
}

static uint32_t dbtcfg_value(const mcp_timing_t *t) {
    return MCP_FIELD_PREP(MCP_DBTCFG_BRP_MASK, t->brp - 1) |
           MCP_FIELD_PREP(MCP_DBTCFG_TSEG1_MASK, t->tseg1 - 1) |
           MCP_FIELD_PREP(MCP_DBTCFG_TSEG2_MASK, t->tseg2 - 1) |
           MCP_FIELD_PREP(MCP_DBTCFG_SJW_MASK, t->sjw - 1);
}

/* Transmitter delay compensation: automatic measurement, offset at the data
 * sample point (in SYSCLK), as Zephyr's CAN_CALC_TDCO. Only useful while the
 * data phase uses a prescaler of 1 or 2. */
static uint32_t tdc_value(bool fd, const mcp_timing_t *data) {
    if (!fd || data->brp > 2) {
        return MCP_FIELD_PREP(MCP_TDC_TDCMOD_MASK, MCP_TDC_TDCMOD_DISABLED);
    }
    uint32_t tdco = (1u + data->tseg1) * data->brp;
    if (tdco > MCP_TDC_TDCO_MAX) {
        tdco = MCP_TDC_TDCO_MAX;
    }
    return MCP_FIELD_PREP(MCP_TDC_TDCMOD_MASK, MCP_TDC_TDCMOD_AUTO) |
           MCP_FIELD_PREP(MCP_TDC_TDCO_MASK, tdco);
}

int mcp_set_timing(mcp_dev_t *dev, const mcp_timing_t *nominal,
                   const mcp_timing_t *data) {
    if (dev->started || !nominal || !timing_valid(nominal, 256, 128, 128)) {
        return MCP_EINVAL;
    }
    if (dev->cfg.fd && (!data || !timing_valid(data, 32, 16, 16))) {
        return MCP_EINVAL;
    }
    int ret = mcp_write_u32(dev, MCP_REG_NBTCFG, nbtcfg_value(nominal));
    if (!ret && dev->cfg.fd) {
        ret = mcp_write_u32(dev, MCP_REG_DBTCFG, dbtcfg_value(data));
    }
    if (!ret) {
        ret = mcp_write_u32(dev, MCP_REG_TDC,
                            tdc_value(dev->cfg.fd, dev->cfg.fd ? data : NULL));
    }
    if (!ret) {
        dev->cfg.nominal = *nominal;
        if (dev->cfg.fd) {
            dev->cfg.data = *data;
        }
    }
    return ret;
}

/* ------------------------------------------------------------------ */
/* Modes and reset                                                     */
/* ------------------------------------------------------------------ */

static int get_opmod(mcp_dev_t *dev, uint8_t *mode) {
    uint32_t con;
    int ret = mcp_read_u32(dev, MCP_REG_CON, &con);
    if (ret == MCP_OK) {
        *mode = (uint8_t)MCP_FIELD_GET(MCP_CON_OPMOD_MASK, con);
    }
    return ret;
}

static int wait_mode(mcp_dev_t *dev, uint8_t mode, int tries) {
    for (int i = 0; i < tries; i++) {
        uint8_t now;
        int ret = get_opmod(dev, &now);
        if (ret == MCP_OK && now == mode) {
            return MCP_OK;
        }
        delay_us(dev, MCP_MODE_POLL_US);
    }
    return MCP_ETIMEDOUT;
}

static int request_mode(mcp_dev_t *dev, uint8_t mode, bool abort_tx) {
    uint8_t b3 = (uint8_t)(mode & 0x07);
    if (abort_tx) {
        b3 |= (uint8_t)(MCP_CON_ABAT >> 24);
    }
    int ret = mcp_write_u8(dev, MCP_REG_CON_B3, b3);
    if (ret) {
        return ret;
    }
    return wait_mode(dev, mode, MCP_MODE_POLL_TRIES);
}

int mcp_set_mode(mcp_dev_t *dev, uint8_t mode) {
    return request_mode(dev, mode, false);
}

int mcp_reset(mcp_dev_t *dev, uint32_t *devid_out) {
    /* RESET is only honoured in configuration mode; a chip left running by
     * an earlier boot is asked to stop first (failure here is normal right
     * after power-up, when the chip is already in configuration mode). */
    request_mode(dev, MCP_MODE_CONFIG, true);

    uint8_t cmd[2] = {0, 0};
    uint8_t rx[2];
    put_cmd(cmd, MCP_SPI_RESET, 0);
    if (dev->io.xfer(dev->io.user, cmd, rx, sizeof(cmd))) {
        return MCP_EIO;
    }
    delay_us(dev, MCP_RESET_DELAY_US);

    /* The oscillator restart can outlast the delay. */
    uint32_t osc = 0;
    int i;
    for (i = 0; i < MCP_RESET_POLL_TRIES; i++) {
        if (mcp_read_u32(dev, MCP_REG_OSC, &osc) == MCP_OK &&
            (osc & MCP_OSC_OSCRDY)) {
            break;
        }
        delay_us(dev, MCP_MODE_POLL_US);
    }
    if (i == MCP_RESET_POLL_TRIES) {
        return MCP_ENODEV;
    }
    if (wait_mode(dev, MCP_MODE_CONFIG, MCP_RESET_POLL_TRIES) != MCP_OK) {
        return MCP_ENODEV;
    }
    /* The reset value of CON has TXQEN and STEF set; a bus of all zeros or
     * all ones fails the CRC long before this. */
    uint32_t con;
    if (mcp_read_u32(dev, MCP_REG_CON, &con) ||
        (con & (MCP_CON_TXQEN | MCP_CON_STEF)) !=
            (MCP_CON_TXQEN | MCP_CON_STEF)) {
        return MCP_ENODEV;
    }
    if (devid_out) {
        *devid_out = 0;
        mcp_read_u32(dev, MCP_REG_DEVID, devid_out);
    }
    return MCP_OK;
}

/* ------------------------------------------------------------------ */
/* Configuration                                                       */
/* ------------------------------------------------------------------ */

static uint8_t plsize_code(uint8_t payload) {
    return payload == 64 ? 7 : 0; /* 64 or 8 bytes */
}

static uint8_t txat_code(int fail_retry_cnt) {
    if (fail_retry_cnt < 0) {
        return MCP_FIFOCON_TXAT_UNLIMITED;
    }
    return fail_retry_cnt == 0 ? MCP_FIFOCON_TXAT_ONE_SHOT
                               : MCP_FIFOCON_TXAT_THREE_SHOT;
}

static void plan_ram(mcp_dev_t *dev) {
    uint8_t payload = dev->cfg.fd ? 64 : 8;
    dev->tx_item = MCP_TXOBJ_HDR + payload;
    dev->rx_item = MCP_RXOBJ_HDR + payload;
    dev->tx_depth = dev->cfg.fd ? 8 : 16;
    dev->tef_depth =
        dev->tx_depth; /* mcp_tx_push() keeps it from overflowing */
    dev->tef_base = 0;
    dev->tx_base = (uint16_t)(dev->tef_depth * MCP_TEFOBJ_SIZE);
    dev->rx_base = (uint16_t)(dev->tx_base + dev->tx_depth * dev->tx_item);
    uint32_t rx = (MCP_RAM_SIZE - dev->rx_base) / dev->rx_item;
    dev->rx_depth = (uint8_t)(rx > 32 ? 32 : rx);
}

static uint32_t fifocon_tx(const mcp_dev_t *dev) {
    return MCP_FIFOCON_TXEN | MCP_FIFOCON_TXATIE |
           MCP_FIELD_PREP(MCP_FIFOCON_PLSIZE_MASK,
                          plsize_code(dev->tx_item - MCP_TXOBJ_HDR)) |
           MCP_FIELD_PREP(MCP_FIFOCON_FSIZE_MASK, dev->tx_depth - 1) |
           MCP_FIELD_PREP(MCP_FIFOCON_TXAT_MASK,
                          txat_code(dev->cfg.fail_retry_cnt));
}

static uint32_t fifocon_rx(const mcp_dev_t *dev) {
    return MCP_FIFOCON_RXTSEN | MCP_FIFOCON_TFNRFNIE | MCP_FIFOCON_RXOVIE |
           MCP_FIELD_PREP(MCP_FIFOCON_PLSIZE_MASK,
                          plsize_code(dev->rx_item - MCP_RXOBJ_HDR)) |
           MCP_FIELD_PREP(MCP_FIFOCON_FSIZE_MASK, dev->rx_depth - 1);
}

#define MCP_INT_ENABLES                                                        \
    (MCP_INT_RXIE | MCP_INT_TEFIE | MCP_INT_TXATIE | MCP_INT_CERRIE |          \
     MCP_INT_SERRIE | MCP_INT_MODIE | MCP_INT_IVMIE | MCP_INT_RXOVIE |         \
     MCP_INT_ECCIE)

typedef struct {
    uint16_t addr;
    uint32_t value;
    uint32_t mask; /* bits compared on read-back */
} reg_init_t;

int mcp_configure(mcp_dev_t *dev, const mcp_config_t *cfg) {
    if (!cfg || (cfg->osc_hz != 40000000 && cfg->osc_hz != 20000000)) {
        return MCP_EINVAL;
    }
    if (!timing_valid(&cfg->nominal, 256, 128, 128) ||
        (cfg->fd && !timing_valid(&cfg->data, 32, 16, 16))) {
        return MCP_EINVAL;
    }
    dev->cfg = *cfg;
    dev->started = false;
    dev->parked = false;
    dev->state = MCP_STATE_ACTIVE;
    plan_ram(dev);

    int ret =
        mcp_write_u32(dev, MCP_REG_ECCCON,
                      MCP_ECCCON_ECCEN | MCP_ECCCON_SECIE | MCP_ECCCON_DEDIE);
    if (ret) {
        return ret;
    }
    /* With ECC on, RAM must be written before it is read or every read
     * raises a double-bit error. */
    static const uint8_t zeros[64];
    for (uint16_t off = 0; off < MCP_RAM_SIZE; off += sizeof(zeros)) {
        ret = mcp_write(dev, MCP_RAM_START + off, zeros, sizeof(zeros));
        if (ret) {
            return ret;
        }
    }

    uint32_t con = MCP_CON_ISOCRCEN | MCP_CON_STEF | MCP_CON_WAKFIL |
                   MCP_FIELD_PREP(MCP_CON_WFT_MASK, MCP_CON_WFT_T11) |
                   MCP_FIELD_PREP(MCP_CON_REQOP_MASK, MCP_MODE_CONFIG);
    if (cfg->fail_retry_cnt >= 0) {
        con |= MCP_CON_RTXAT; /* honour TXAT in FIFOCON */
    }
    uint32_t tbcpre = cfg->osc_hz / 1000000 - 1; /* 1 us time base */

    const reg_init_t regs[] = {
        {MCP_REG_CON, con, ~(MCP_CON_OPMOD_MASK | MCP_CON_BUSY)},
        {MCP_REG_NBTCFG, nbtcfg_value(&cfg->nominal), 0xffffffffu},
        {MCP_REG_DBTCFG, cfg->fd ? dbtcfg_value(&cfg->data) : 0x00000000u,
         cfg->fd ? 0xffffffffu : 0},
        {MCP_REG_TDC, tdc_value(cfg->fd, &cfg->data),
         MCP_TDC_TDCMOD_MASK | MCP_TDC_TDCO_MASK},
        {MCP_REG_TSCON,
         MCP_TSCON_TBCEN | MCP_FIELD_PREP(MCP_TSCON_TBCPRE_MASK, tbcpre),
         MCP_TSCON_TBCEN | MCP_TSCON_TBCPRE_MASK},
        {MCP_REG_TEFCON,
         MCP_TEFCON_TEFNEIE |
             MCP_FIELD_PREP(MCP_TEFCON_FSIZE_MASK, dev->tef_depth - 1),
         MCP_TEFCON_FSIZE_MASK | MCP_TEFCON_TEFNEIE | MCP_TEFCON_TEFTSEN},
        {MCP_REG_FIFOCON(MCP_FIFO_TX), fifocon_tx(dev),
         MCP_FIFOCON_PLSIZE_MASK | MCP_FIFOCON_FSIZE_MASK |
             MCP_FIFOCON_TXAT_MASK | MCP_FIFOCON_TXEN | MCP_FIFOCON_TXATIE},
        {MCP_REG_FIFOCON(MCP_FIFO_RX), fifocon_rx(dev),
         MCP_FIFOCON_PLSIZE_MASK | MCP_FIFOCON_FSIZE_MASK | MCP_FIFOCON_TXEN |
             MCP_FIFOCON_RXTSEN | MCP_FIFOCON_TFNRFNIE | MCP_FIFOCON_RXOVIE},
        {MCP_REG_INT, MCP_INT_ENABLES, 0xffff0000u},
    };

    for (size_t i = 0; i < sizeof(regs) / sizeof(regs[0]); i++) {
        ret = mcp_write_u32(dev, regs[i].addr, regs[i].value);
        if (ret) {
            return ret;
        }
    }
    ret = mcp_set_filter(dev, 0, 0, 0, false, true);
    if (ret) {
        return ret;
    }
    /* Read everything back: a write the chip refused or mangled shows up
     * here rather than as a misconfigured bus later. */
    for (size_t i = 0; i < sizeof(regs) / sizeof(regs[0]); i++) {
        uint32_t got;
        ret = mcp_read_u32(dev, regs[i].addr, &got);
        if (ret) {
            return ret;
        }
        if ((got ^ regs[i].value) & regs[i].mask) {
            return MCP_EIO;
        }
    }
    return take_write_errors(dev);
}

int mcp_set_filter(mcp_dev_t *dev, uint8_t m, uint32_t id, uint32_t mask,
                   bool ext, bool enable) {
    if (m >= MCP_NUM_FILTERS) {
        return MCP_EINVAL;
    }
    int ret = mcp_write_u8(dev, MCP_REG_FLTCON_BYTE(m), 0);
    if (ret || !enable) {
        return ret;
    }
    uint32_t obj, msk;
    if (mask == 0) {
        obj = 0;
        msk = 0; /* MIDE clear: standard and extended both match */
    } else if (ext) {
        obj = MCP_FLTOBJ_EXIDE |
              MCP_FIELD_PREP(MCP_FLTOBJ_SID_MASK, (id >> 18) & 0x7ff) |
              MCP_FIELD_PREP(MCP_FLTOBJ_EID_MASK, id & 0x3ffff);
        msk = MCP_MASK_MIDE |
              MCP_FIELD_PREP(MCP_MASK_MSID_MASK, (mask >> 18) & 0x7ff) |
              MCP_FIELD_PREP(MCP_MASK_MEID_MASK, mask & 0x3ffff);
    } else {
        obj = MCP_FIELD_PREP(MCP_FLTOBJ_SID_MASK, id & 0x7ff);
        msk = MCP_MASK_MIDE | MCP_FIELD_PREP(MCP_MASK_MSID_MASK, mask & 0x7ff);
    }
    ret = mcp_write_u32(dev, MCP_REG_FLTOBJ(m), obj);
    if (!ret) {
        ret = mcp_write_u32(dev, MCP_REG_FLTMASK(m), msk);
    }
    if (!ret) {
        ret = mcp_write_u8(dev, MCP_REG_FLTCON_BYTE(m),
                           (uint8_t)(MCP_FLTCON_FLTEN | MCP_FIFO_RX));
    }
    return ret;
}

/* ------------------------------------------------------------------ */
/* FIFO control                                                        */
/* ------------------------------------------------------------------ */

/* Reset one FIFO while the chip is running (not in configuration mode, where
 * FRESET never clears). */
static int fifo_reset(mcp_dev_t *dev, uint16_t con_addr) {
    int ret =
        mcp_write_u8(dev, con_addr + 1, (uint8_t)(MCP_FIFOCON_FRESET >> 8));
    if (ret) {
        return ret;
    }
    for (int i = 0; i < MCP_FRESET_POLL_TRIES; i++) {
        uint8_t b;
        ret = mcp_read(dev, con_addr + 1, &b, 1);
        if (ret) {
            return ret;
        }
        if (!(b & (MCP_FIFOCON_FRESET >> 8))) {
            return MCP_OK;
        }
        delay_us(dev, 10);
    }
    return MCP_ETIMEDOUT;
}

/* Report every frame still in the TX FIFO as failed and forget them. */
static void fail_inflight(mcp_dev_t *dev, const mcp_events_t *ev, void *arg) {
    while (dev->tx_inflight) {
        uint32_t seq = dev->tef_seq_next;
        dev->tef_seq_next = (seq + 1) & MCP_SEQ_MASK;
        dev->tx_inflight--;
        if (ev && ev->on_tx_done) {
            ev->on_tx_done(arg, seq, false);
        }
    }
    dev->tx_damaged = 0;
}

/* Bring the driver's FIFO indices back to the start. Only valid in
 * configuration mode, where the chip itself holds every FIFO in reset: FRESET
 * reads 1 until the chip leaves that mode, so it must not be waited on. */
static void restart_fifo_indices(mcp_dev_t *dev) {
    dev->tx_head = 0;
    dev->rx_tail = 0;
    dev->rx_released = 0;
    dev->tef_tail = 0;
    dev->tef_stall = 0;
    dev->tef_seq_next = dev->tx_seq_next;
    dev->tx_damaged = 0;
    dev->tx_ecc_repeats = 0;
    dev->tx_ecc_giveup = false;
}

int mcp_start(mcp_dev_t *dev, uint8_t target_mode) {
    if (dev->started) {
        return MCP_EINVAL;
    }
    restart_fifo_indices(dev);
    dev->target_mode = target_mode;
    int ret = mcp_set_mode(dev, target_mode);
    if (ret) {
        mcp_set_mode(dev, MCP_MODE_CONFIG);
        return ret;
    }
    dev->started = true;
    dev->parked = false;
    dev->state = MCP_STATE_ACTIVE;
    return MCP_OK;
}

static int service_tef(mcp_dev_t *dev, const mcp_events_t *ev, void *arg);

static int park(mcp_dev_t *dev, const mcp_events_t *ev, void *arg) {
    service_tef(dev, ev, arg); /* completions that made it out first */
    int ret = request_mode(dev, MCP_MODE_CONFIG, true);
    fail_inflight(dev, ev, arg);
    restart_fifo_indices(dev);
    return ret;
}

int mcp_stop(mcp_dev_t *dev, const mcp_events_t *ev, void *arg) {
    if (!dev->started) {
        return MCP_EINVAL;
    }
    int ret = park(dev, ev, arg);
    dev->started = false;
    dev->parked = false;
    return ret;
}

int mcp_recover(mcp_dev_t *dev, const mcp_events_t *ev, void *arg) {
    if (!dev->started || !dev->parked) {
        return MCP_EINVAL;
    }
    /* Configuration mode cleared TEC and REC. */
    int ret = mcp_set_mode(dev, dev->target_mode);
    if (ret) {
        return ret;
    }
    dev->parked = false;
    mcp_state_t old = dev->state;
    dev->state = MCP_STATE_ACTIVE;
    if (old != dev->state && ev && ev->on_state) {
        ev->on_state(arg, old, dev->state);
    }
    return MCP_OK;
}

/* ------------------------------------------------------------------ */
/* Message RAM errors                                                  */
/* ------------------------------------------------------------------ */

/* The chip found a damaged word while loading a frame to send. On a bus it
 * stops in restricted mode with the frame still queued, so the frame can be
 * written again and goes out intact once the mode is put back. If it did not
 * stop, the frame may have gone out damaged: repair it for any retry, but
 * report it as failed. */
static int repair_tx(mcp_dev_t *dev, uint16_t off) {
    uint8_t slot = (uint8_t)((off - dev->tx_base) / dev->tx_item);
    uint8_t oldest = (uint8_t)((dev->tx_head + dev->tx_depth -
                                dev->tx_inflight % dev->tx_depth) %
                               dev->tx_depth);
    uint8_t ahead = (uint8_t)((slot + dev->tx_depth - oldest) % dev->tx_depth);
    if (ahead >= dev->tx_inflight) {
        return MCP_OK; /* not in use; the next frame overwrites it */
    }
    uint32_t seq = (dev->tef_seq_next + ahead) & MCP_SEQ_MASK;
    if (dev->tx_ecc_repeats && dev->tx_ecc_seq == seq) {
        dev->tx_ecc_repeats++;
    } else {
        dev->tx_ecc_seq = seq;
        dev->tx_ecc_repeats = 1;
    }
    if (dev->tx_ecc_repeats > MCP_TX_ECC_LIMIT) {
        dev->tx_ecc_giveup = true; /* the RAM itself is bad */
        return MCP_OK;
    }
    uint8_t mode;
    int ret = get_opmod(dev, &mode);
    if (ret) {
        return ret;
    }
    if (mode != MCP_MODE_RESTRICTED) {
        dev->tx_damaged |= (uint16_t)(1u << slot);
    }
    for (int attempt = 0; attempt < MCP_TX_WRITE_TRIES; attempt++) {
        ret = mcp_write(
            dev, (uint16_t)(MCP_RAM_START + dev->tx_base + slot * dev->tx_item),
            &dev->txobjs[slot * dev->tx_item], dev->tx_item);
        if (!ret) {
            ret = take_write_errors(dev);
        }
        if (!ret) {
            dev->stats.tx_ecc_repairs++;
            return MCP_OK;
        }
    }
    return ret;
}

/* Take the ECC error the chip has latched, if any: count and clear it, and
 * repair the transmit object if that is what it hit. *off is the damaged
 * word's RAM offset. The chip keeps only the latest address, so an error
 * somewhere else can hide one in the words just read: read them again. */
static int take_ecc_error(mcp_dev_t *dev, bool *hit, uint16_t *off) {
    uint32_t s;
    *hit = false;
    int ret = mcp_read_u32(dev, MCP_REG_ECCSTAT, &s);
    if (ret || !(s & (MCP_ECCSTAT_SECIF | MCP_ECCSTAT_DEDIF))) {
        return ret;
    }
    *hit = true;
    /* A double error sets the single flag as well. */
    if (s & MCP_ECCSTAT_DEDIF) {
        dev->stats.ecc_ded++;
    } else {
        dev->stats.ecc_sec++;
    }
    ret = mcp_write_u8(dev, MCP_REG_ECCSTAT, 0);
    if (ret) {
        return ret;
    }
    *off =
        (uint16_t)(MCP_FIELD_GET(MCP_ECCSTAT_ERRADDR_MASK, s) - MCP_RAM_START);
    if (dev->started && !dev->parked && *off >= dev->tx_base &&
        *off < dev->tx_base + dev->tx_depth * dev->tx_item) {
        return repair_tx(dev, *off);
    }
    return MCP_OK;
}

/* ------------------------------------------------------------------ */
/* Transmit                                                            */
/* ------------------------------------------------------------------ */

static uint32_t encode_id(uint32_t id, bool ide) {
    if (ide) {
        return MCP_FIELD_PREP(MCP_OBJ_ID_SID_MASK, (id >> 18) & 0x7ff) |
               MCP_FIELD_PREP(MCP_OBJ_ID_EID_MASK, id & 0x3ffff);
    }
    return MCP_FIELD_PREP(MCP_OBJ_ID_SID_MASK, id & 0x7ff);
}

static uint32_t decode_id(uint32_t raw, bool ide) {
    uint32_t sid = MCP_FIELD_GET(MCP_OBJ_ID_SID_MASK, raw);
    if (ide) {
        return (sid << 18) | MCP_FIELD_GET(MCP_OBJ_ID_EID_MASK, raw);
    }
    return sid;
}

int mcp_tx_push(mcp_dev_t *dev, const mcp_frame_t *frame, uint32_t *seq_out) {
    if (!dev->started || dev->parked) {
        return MCP_EINVAL;
    }
    if (frame->dlc > 15 || (!frame->fdf && (frame->dlc > 8 || frame->brs)) ||
        (frame->fdf && (!dev->cfg.fd || frame->rtr)) ||
        frame->id > (frame->ide ? 0x1fffffffu : 0x7ffu)) {
        return MCP_EINVAL;
    }
    uint8_t len = frame->rtr ? 0 : mcp_dlc_to_len(frame->dlc);

    /* A sent frame frees its TX slot before its transmit event is read, so
     * room in the TX FIFO is not enough: the event needs a TEF slot too. */
    if (dev->tx_inflight >= dev->tef_depth) {
        return MCP_ENOSPC;
    }

    uint8_t sta_ua[8];
    int ret = mcp_read(dev, MCP_REG_FIFOSTA(MCP_FIFO_TX), sta_ua, 8);
    if (ret) {
        return ret;
    }
    if (!(get_le32(sta_ua) & MCP_FIFOSTA_TFNRFNIF)) {
        return MCP_ENOSPC;
    }
    uint32_t ua = get_le32(&sta_ua[4]);
    if (ua < dev->tx_base ||
        ua >= dev->tx_base + (uint32_t)dev->tx_depth * dev->tx_item ||
        (ua - dev->tx_base) % dev->tx_item) {
        return MCP_EIO;
    }

    uint32_t seq = dev->tx_seq_next;
    uint8_t obj[MCP_TXOBJ_HDR + MCP_MAX_PAYLOAD];
    uint32_t flags = MCP_FIELD_PREP(MCP_OBJ_FLAGS_DLC_MASK, frame->dlc) |
                     MCP_FIELD_PREP(MCP_OBJ_FLAGS_SEQ_MASK, seq);
    if (frame->ide) {
        flags |= MCP_OBJ_FLAGS_IDE;
    }
    if (frame->rtr) {
        flags |= MCP_OBJ_FLAGS_RTR;
    }
    if (frame->fdf) {
        flags |= MCP_OBJ_FLAGS_FDF;
    }
    if (frame->brs) {
        flags |= MCP_OBJ_FLAGS_BRS;
    }
    if (frame->esi) {
        flags |= MCP_OBJ_FLAGS_ESI;
    }
    put_le32(&obj[0], encode_id(frame->id, frame->ide));
    put_le32(&obj[4], flags);
    size_t padded = (len + 3u) & ~3u;
    memset(&obj[MCP_TXOBJ_HDR], 0, MCP_MAX_PAYLOAD);
    memcpy(&obj[MCP_TXOBJ_HDR], frame->data, len);

    /* Write the object, then make sure the chip saw it intact before the
     * frame is released onto the bus. */
    for (int attempt = 0;; attempt++) {
        ret = mcp_write(dev, (uint16_t)(MCP_RAM_START + ua), obj,
                        MCP_TXOBJ_HDR + padded);
        if (!ret) {
            ret = take_write_errors(dev);
        }
        if (!ret) {
            break;
        }
        if (attempt + 1 >= MCP_TX_WRITE_TRIES) {
            return MCP_EIO;
        }
    }

    const uint8_t go = (uint8_t)((MCP_FIFOCON_UINC | MCP_FIFOCON_TXREQ) >> 8);
    for (int attempt = 0;; attempt++) {
        ret = mcp_write_u8(dev, MCP_REG_FIFOCON(MCP_FIFO_TX) + 1, go);
        if (ret) {
            return ret;
        }
        if (take_write_errors(dev) == MCP_OK) {
            break;
        }
        /* WRITE_SAFE refuses a damaged write: if the user address did not
         * move, the trigger was dropped and is sent again. */
        uint32_t ua_now;
        ret = mcp_read_u32(dev, MCP_REG_FIFOUA(MCP_FIFO_TX), &ua_now);
        if (ret) {
            return ret;
        }
        if (ua_now != ua) {
            break;
        }
        dev->stats.uinc_retries++;
        if (attempt + 1 >= MCP_TX_WRITE_TRIES) {
            return MCP_EIO;
        }
    }

    dev->tx_seq_next = (seq + 1) & MCP_SEQ_MASK;
    uint8_t slot = (uint8_t)((ua - dev->tx_base) / dev->tx_item);
    memcpy(&dev->txobjs[slot * dev->tx_item], obj, dev->tx_item);
    dev->tx_damaged &= (uint16_t)~(1u << slot);
    dev->tx_head = (uint8_t)((slot + 1) % dev->tx_depth);
    dev->tx_inflight++;
    dev->stats.tx_frames++;
    if (seq_out) {
        *seq_out = seq;
    }
    return MCP_OK;
}

/* ------------------------------------------------------------------ */
/* Receive and transmit events                                         */
/* ------------------------------------------------------------------ */

static int uinc(mcp_dev_t *dev, uint16_t con_addr) {
    return mcp_write_u8(dev, con_addr + 1, (uint8_t)(MCP_FIFOCON_UINC >> 8));
}

static void decode_rx(const mcp_dev_t *dev, const uint8_t *obj,
                      mcp_frame_t *f) {
    uint32_t flags = get_le32(&obj[4]);
    f->ide = (flags & MCP_OBJ_FLAGS_IDE) != 0;
    f->rtr = (flags & MCP_OBJ_FLAGS_RTR) != 0;
    f->fdf = (flags & MCP_OBJ_FLAGS_FDF) != 0;
    f->brs = (flags & MCP_OBJ_FLAGS_BRS) != 0;
    f->esi = (flags & MCP_OBJ_FLAGS_ESI) != 0;
    f->dlc = (uint8_t)MCP_FIELD_GET(MCP_OBJ_FLAGS_DLC_MASK, flags);
    f->id = decode_id(get_le32(&obj[0]), f->ide);
    f->timestamp = get_le32(&obj[8]);
    f->len = f->rtr ? 0 : mcp_dlc_to_len(f->dlc);
    if (!f->fdf && f->len > 8) {
        f->len = 8; /* classic DLC 9..15 still means 8 bytes */
    }
    if (f->len > dev->rx_item - MCP_RXOBJ_HDR) {
        f->len = (uint8_t)(dev->rx_item - MCP_RXOBJ_HDR);
    }
    memcpy(f->data, &obj[MCP_RXOBJ_HDR], f->len);
}

/* How many objects, starting at rx_tail, one SPI read may take. FIFOCI would
 * give the exact count but cannot be trusted (erratum), so go by the flags:
 * half full means at least half the depth is waiting. */
static uint8_t rx_batch(const mcp_dev_t *dev, uint32_t sta) {
    uint8_t n = 1;
    if (sta & MCP_FIFOSTA_TFHRFHIF) {
        n = dev->rx_depth / 2;
        if (n > MCP_RX_BATCH_BYTES / dev->rx_item) {
            n = (uint8_t)(MCP_RX_BATCH_BYTES / dev->rx_item);
        }
        if (n > dev->rx_depth - dev->rx_tail) {
            n = (uint8_t)(dev->rx_depth - dev->rx_tail); /* up to the wrap */
        }
    }
    return n;
}

/* Read one receive object again after an ECC error in the batch it was in. */
static int reread_rx(mcp_dev_t *dev, uint32_t ua, bool *damaged) {
    *damaged = true;
    for (int i = 0; i < MCP_ECC_READ_TRIES; i++) {
        bool hit;
        uint16_t off;
        int ret = mcp_read(dev, (uint16_t)(MCP_RAM_START + ua), dev->rxobjs,
                           dev->rx_item);
        if (!ret) {
            ret = take_ecc_error(dev, &hit, &off);
        }
        if (ret) {
            return ret;
        }
        if (!hit) {
            *damaged = false;
            return MCP_OK;
        }
        if (off >= ua && off < ua + dev->rx_item) {
            return MCP_OK;
        }
    }
    return MCP_OK;
}

static int service_rx(mcp_dev_t *dev, const mcp_events_t *ev, void *arg) {
    const uint16_t con = MCP_REG_FIFOCON(MCP_FIFO_RX);
    for (int guard = 0; guard < 2 * dev->rx_depth + 2; guard++) {
        uint8_t sta_ua[8];
        int ret = mcp_read(dev, MCP_REG_FIFOSTA(MCP_FIFO_RX), sta_ua, 8);
        if (ret) {
            return ret;
        }
        uint32_t sta = get_le32(sta_ua);
        uint32_t ua = get_le32(&sta_ua[4]);
        if (sta & MCP_FIFOSTA_RXOVIF) {
            dev->stats.rx_overflows++;
            mcp_write_u8(dev, MCP_REG_FIFOSTA(MCP_FIFO_RX), 0);
        }
        if (!(sta & MCP_FIFOSTA_TFNRFNIF)) {
            dev->rx_released = 0;
            return MCP_OK;
        }
        if (ua < dev->rx_base ||
            ua >= dev->rx_base + (uint32_t)dev->rx_depth * dev->rx_item ||
            (ua - dev->rx_base) % dev->rx_item) {
            return MCP_EIO;
        }
        uint8_t idx = (uint8_t)((ua - dev->rx_base) / dev->rx_item);
        uint8_t behind =
            (uint8_t)((dev->rx_tail + dev->rx_depth - idx) % dev->rx_depth);
        if (behind && behind <= dev->rx_released) {
            /* That many UINCs were refused (WRITE_SAFE CRC): the objects
             * are ones already delivered. Release them again instead of
             * repeating them. */
            dev->stats.uinc_retries += behind;
            for (uint8_t i = 0; i < behind; i++) {
                ret = uinc(dev, con);
                if (ret) {
                    return ret;
                }
            }
            dev->rx_released = behind;
            continue;
        }
        dev->rx_released = 0;
        if (behind) {
            dev->stats.rx_tail_resyncs++;
            dev->rx_tail = idx;
        }

        uint8_t batch = rx_batch(dev, sta);
        ret = mcp_read(dev, (uint16_t)(MCP_RAM_START + ua), dev->rxobjs,
                       (size_t)batch * dev->rx_item);
        bool hit = false, damaged = false;
        uint16_t off;
        if (!ret) {
            ret = take_ecc_error(dev, &hit, &off);
        }
        if (!ret && hit) {
            batch = 1; /* one at a time, to lose only the damaged one */
            ret = reread_rx(dev, ua, &damaged);
        }
        if (ret) {
            return ret;
        }
        /* Release the objects before delivering them: the callbacks take
         * time, and the chip may need the room. */
        uint32_t last = get_le32(&dev->rxobjs[8]);
        uint8_t good = 0;
        while (good < batch) {
            uint32_t ts = get_le32(&dev->rxobjs[good * dev->rx_item + 8]);
            if ((int32_t)(ts - last) < 0) {
                break; /* older than its predecessor: not written yet */
            }
            last = ts;
            ret = uinc(dev, con);
            if (ret) {
                break;
            }
            good++;
            dev->rx_released++;
            dev->rx_tail = (uint8_t)((dev->rx_tail + 1) % dev->rx_depth);
        }
        if (damaged && good) {
            dev->stats.rx_ecc_dropped++;
            good = 0;
        }
        for (uint8_t i = 0; i < good; i++) {
            mcp_frame_t f;
            decode_rx(dev, &dev->rxobjs[i * dev->rx_item], &f);
            dev->stats.rx_frames++;
            if (ev && ev->on_rx) {
                ev->on_rx(arg, &f);
            }
        }
        if (ret) {
            return ret;
        }
    }
    return MCP_OK;
}

static void complete_tx(mcp_dev_t *dev, const mcp_events_t *ev, void *arg,
                        bool ok) {
    uint32_t seq = dev->tef_seq_next;
    dev->tef_seq_next = (seq + 1) & MCP_SEQ_MASK;
    if (dev->tx_inflight) {
        uint16_t slot = (uint16_t)(1u << ((dev->tx_head + dev->tx_depth -
                                           dev->tx_inflight % dev->tx_depth) %
                                          dev->tx_depth));
        ok = ok && !(dev->tx_damaged & slot);
        dev->tx_damaged &= (uint16_t)~slot;
        dev->tx_inflight--;
    }
    if (ev && ev->on_tx_done) {
        ev->on_tx_done(arg, seq, ok);
    }
}

static int service_tef(mcp_dev_t *dev, const mcp_events_t *ev, void *arg) {
    bool consumed = false;
    for (int guard = 0; guard < 2 * dev->tef_depth + 2; guard++) {
        uint8_t sta_ua[8];
        int ret = mcp_read(dev, MCP_REG_TEFSTA, sta_ua, 8);
        if (ret) {
            return ret;
        }
        if (!(get_le32(sta_ua) & MCP_TEFSTA_TEFNEIF)) {
            return MCP_OK;
        }
        uint32_t ua = get_le32(&sta_ua[4]);
        if (ua < dev->tef_base ||
            ua >= dev->tef_base + (uint32_t)dev->tef_depth * MCP_TEFOBJ_SIZE ||
            (ua - dev->tef_base) % MCP_TEFOBJ_SIZE) {
            return MCP_EIO;
        }
        uint8_t idx = (uint8_t)((ua - dev->tef_base) / MCP_TEFOBJ_SIZE);
        uint8_t prev =
            (uint8_t)((dev->tef_tail + dev->tef_depth - 1) % dev->tef_depth);
        if (consumed && idx == prev) {
            dev->stats.uinc_retries++;
            uinc(dev, MCP_REG_TEFCON);
            continue;
        }
        dev->tef_tail = idx;

        uint8_t obj[MCP_TEFOBJ_SIZE];
        ret = mcp_read(dev, (uint16_t)(MCP_RAM_START + ua), obj, sizeof(obj));
        if (ret) {
            return ret;
        }
        uint32_t seq = MCP_FIELD_GET(MCP_OBJ_FLAGS_SEQ_MASK, get_le32(&obj[4]));
        if (dev->tx_inflight && seq != dev->tef_seq_next) {
            bool hit;
            uint16_t off;
            ret = take_ecc_error(dev, &hit, &off);
            if (ret) {
                return ret;
            }
            if (hit && off >= ua && off < ua + MCP_TEFOBJ_SIZE) {
                /* The sequence number is damaged. Events come in order, so
                 * this one is for the oldest frame. */
                dev->stats.tef_resyncs++;
                seq = dev->tef_seq_next;
            }
        }

        if (dev->tx_inflight == 0) {
            /* Nothing outstanding: a leftover event, drop it. */
            dev->stats.tef_resyncs++;
        } else if (seq != dev->tef_seq_next) {
            uint32_t ahead = (seq - dev->tef_seq_next) & MCP_SEQ_MASK;
            if (ahead < dev->tx_inflight) {
                /* Events for earlier frames are missing; those frames left
                 * the FIFO, so they were sent. */
                dev->stats.tef_resyncs++;
                while (dev->tef_seq_next != seq) {
                    complete_tx(dev, ev, arg, true);
                }
                complete_tx(dev, ev, arg, true);
            } else if (++dev->tef_stall < MCP_TEF_STALL_LIMIT) {
                /* An object from the past: the chip has flagged the event
                 * but not yet written it (errata). Try again next pass. */
                dev->stats.tef_stale++;
                return MCP_OK;
            } else {
                /* Still stale after several passes: trust the flag. */
                dev->stats.tef_resyncs++;
                complete_tx(dev, ev, arg, true);
            }
        } else {
            complete_tx(dev, ev, arg, true);
        }
        dev->tef_stall = 0;

        ret = uinc(dev, MCP_REG_TEFCON);
        if (ret) {
            return ret;
        }
        dev->tef_tail = (uint8_t)((dev->tef_tail + 1) % dev->tef_depth);
        consumed = true;
    }
    return MCP_OK;
}

/* Transmit attempts exhausted (one-shot or three-shot): the chip has
 * dropped TXREQ for the FIFO. Fail everything still queued and start the
 * FIFO afresh. */
static int service_txat(mcp_dev_t *dev, const mcp_events_t *ev, void *arg) {
    uint32_t sta;
    int ret = mcp_read_u32(dev, MCP_REG_FIFOSTA(MCP_FIFO_TX), &sta);
    if (ret || !(sta & MCP_FIFOSTA_TXATIF)) {
        return ret;
    }
    service_tef(dev, ev, arg);
    if (ev && ev->on_bus_error) {
        uint32_t berr = 0;
        if (sta & MCP_FIFOSTA_TXLARB) {
            berr |= MCP_BERR_ARB_LOST;
        }
        if (sta & MCP_FIFOSTA_TXERR) {
            berr |= MCP_BERR_BIT;
        }
        if (berr) {
            ev->on_bus_error(arg, berr);
        }
    }
    fail_inflight(dev, ev, arg);
    mcp_write_u8(dev, MCP_REG_FIFOSTA(MCP_FIFO_TX), 0);
    ret = fifo_reset(dev, MCP_REG_FIFOCON(MCP_FIFO_TX));
    dev->tx_head = 0;
    dev->tef_seq_next = dev->tx_seq_next;
    return ret;
}

static int service_ivm(mcp_dev_t *dev, const mcp_events_t *ev, void *arg) {
    uint32_t d;
    int ret = mcp_read_u32(dev, MCP_REG_BDIAG1, &d);
    if (ret) {
        return ret;
    }
    mcp_write_u32(dev, MCP_REG_BDIAG1, 0);
    uint32_t berr = 0;
    if (d & MCP_BDIAG1_NACKERR) {
        berr |= MCP_BERR_ACK;
    }
    if (d & (MCP_BDIAG1_NBIT0ERR | MCP_BDIAG1_NBIT1ERR | MCP_BDIAG1_DBIT0ERR |
             MCP_BDIAG1_DBIT1ERR)) {
        berr |= MCP_BERR_BIT;
    }
    if (d & (MCP_BDIAG1_NFORMERR | MCP_BDIAG1_DFORMERR)) {
        berr |= MCP_BERR_FORM;
    }
    if (d & (MCP_BDIAG1_NSTUFERR | MCP_BDIAG1_DSTUFERR)) {
        berr |= MCP_BERR_STUFF;
    }
    if (d & (MCP_BDIAG1_NCRCERR | MCP_BDIAG1_DCRCERR)) {
        berr |= MCP_BERR_CRC;
    }
    dev->stats.bus_errors++;
    if (berr && ev && ev->on_bus_error) {
        ev->on_bus_error(arg, berr);
    }
    return MCP_OK;
}

/* One frame's slot keeps failing however often it is rewritten. Give up on
 * what is queued instead of retrying for ever; the FIFO restarts empty. */
static int give_up_tx(mcp_dev_t *dev, const mcp_events_t *ev, void *arg) {
    int ret = service_rx(dev, ev, arg); /* the restart empties this too */
    int parked = park(dev, ev, arg);
    dev->stats.tx_ecc_failures++;
    if (!parked) {
        parked = mcp_set_mode(dev, dev->target_mode);
    }
    return parked ? parked : ret;
}

int mcp_get_trec(mcp_dev_t *dev, mcp_state_t *state, uint8_t *tec,
                 uint8_t *rec) {
    uint32_t t;
    int ret = mcp_read_u32(dev, MCP_REG_TREC, &t);
    if (ret) {
        return ret;
    }
    mcp_state_t s = MCP_STATE_ACTIVE;
    if (t & MCP_TREC_TXBO) {
        s = MCP_STATE_BUS_OFF;
    } else if (t & (MCP_TREC_TXBP | MCP_TREC_RXBP)) {
        s = MCP_STATE_PASSIVE;
    } else if (t & (MCP_TREC_TXWARN | MCP_TREC_RXWARN | MCP_TREC_EWARN)) {
        s = MCP_STATE_WARNING;
    }
    if (state) {
        *state = s;
    }
    if (tec) {
        *tec = (uint8_t)MCP_FIELD_GET(MCP_TREC_TEC_MASK, t);
    }
    if (rec) {
        *rec = (uint8_t)MCP_FIELD_GET(MCP_TREC_REC_MASK, t);
    }
    return MCP_OK;
}

static int service_state(mcp_dev_t *dev, const mcp_events_t *ev, void *arg) {
    if (dev->parked) {
        return MCP_OK; /* configuration mode: counters read as reset */
    }
    mcp_state_t s;
    int ret = mcp_get_trec(dev, &s, NULL, NULL);
    if (ret || s == dev->state) {
        return ret;
    }
    mcp_state_t old = dev->state;
    dev->state = s;
    if (ev && ev->on_state) {
        ev->on_state(arg, old, s);
    }
    if (s == MCP_STATE_BUS_OFF && dev->started) {
        /* The MCP251xFD rejoins the bus by itself after 128 x 11 recessive
         * bits. The TWAI contract is that a bus-off node stays off until
         * recovered, so park it in configuration mode. */
        dev->parked = true;
        ret = park(dev, ev, arg);
    }
    return ret;
}

static int service_mode(mcp_dev_t *dev) {
    uint8_t now;
    int ret = get_opmod(dev, &now);
    if (ret || !dev->started || dev->parked || now == dev->target_mode) {
        return ret;
    }
    /* System error (MAB underflow/overflow, errata) or anything else that
     * moved the chip: put it back. */
    dev->stats.mode_restores++;
    return mcp_set_mode(dev, dev->target_mode);
}

int mcp_service(mcp_dev_t *dev, const mcp_events_t *ev, void *arg) {
    uint32_t intr;
    int ret = mcp_read_u32(dev, MCP_REG_INT, &intr);
    if (ret) {
        return ret;
    }
    uint32_t pending = intr & MCP_INT_IF_MASK & (intr >> MCP_INT_IE_SHIFT);
    bool poll_state =
        dev->state == MCP_STATE_WARNING || dev->state == MCP_STATE_PASSIVE;
    if (!pending) {
        /* No CERRIF on the way back down from warning or passive (Linux
         * mcp251xfd): poll the counters while not error active. */
        if (poll_state) {
            ret = service_state(dev, ev, arg);
        }
        return ret ? ret : 0;
    }

    /* Clear the flags this pass handles; writing 1 elsewhere is a no-op,
     * so a flag that rises meanwhile survives for the next pass. */
    uint32_t clear = pending & MCP_INT_IF_CLEARABLE;
    if (clear) {
        uint8_t lo[2] = {(uint8_t)~clear, (uint8_t)(~clear >> 8)};
        ret = mcp_write(dev, MCP_REG_INT, lo, 2);
        if (ret) {
            return ret;
        }
    }

    /* First: a transmit object repaired here must be known to be damaged
     * before its event is read, and written before the mode is put back. */
    if (pending & MCP_INT_ECCIF) {
        bool hit;
        uint16_t off;
        ret = take_ecc_error(dev, &hit, &off);
    }
    if (!ret && (pending & MCP_INT_TEFIF)) {
        ret = service_tef(dev, ev, arg);
    }
    if (!ret && (pending & MCP_INT_TXATIF)) {
        ret = service_txat(dev, ev, arg);
    }
    if (!ret && (pending & (MCP_INT_RXIF | MCP_INT_RXOVIF))) {
        ret = service_rx(dev, ev, arg);
    }
    if (!ret && (pending & MCP_INT_IVMIF)) {
        ret = service_ivm(dev, ev, arg);
    }
    if (pending & MCP_INT_SERRIF) {
        dev->stats.serr++;
    }
    if (!ret && ((pending & MCP_INT_CERRIF) || poll_state)) {
        ret = service_state(dev, ev, arg);
    }
    if (!ret && (pending & (MCP_INT_MODIF | MCP_INT_SERRIF))) {
        ret = service_mode(dev);
    }
    if (!ret && dev->tx_ecc_giveup && dev->started && !dev->parked) {
        ret = give_up_tx(dev, ev, arg);
    }
    return ret ? ret : 1;
}
