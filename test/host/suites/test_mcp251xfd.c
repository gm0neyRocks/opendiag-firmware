/* SPDX-License-Identifier: GPL-3.0-only */
/*
 * MCP251xFD core (components/esp_twai_mcp251xfd) against the simulated chip
 * in fakes/sim_mcp251xfd.c: SPI framing and CRC, bit timing, RAM layout,
 * transmit order, receive FIFO wrap, and each errata workaround.
 */
#include <string.h>

#include "mcp251xfd_core.h"
#include "mcp251xfd_regs.h"
#include "sim_mcp251xfd.h"
#include "td_test.h"

static sim_mcp_t sim;
static mcp_dev_t dev;

#define MAX_EVENTS 512
static mcp_frame_t rx[MAX_EVENTS];
static int nrx;
static struct {
    uint32_t seq;
    bool ok;
} txd[MAX_EVENTS];
static int ntxd;
static mcp_state_t states[16][2];
static int nstates;
static uint32_t berr_seen;

static void on_rx(void *arg, const mcp_frame_t *f) {
    if (nrx < MAX_EVENTS)
        rx[nrx++] = *f;
}
static void on_tx_done(void *arg, uint32_t seq, bool ok) {
    if (ntxd < MAX_EVENTS) {
        txd[ntxd].seq = seq;
        txd[ntxd].ok = ok;
        ntxd++;
    }
}
static void on_state(void *arg, mcp_state_t o, mcp_state_t n) {
    if (nstates < 16) {
        states[nstates][0] = o;
        states[nstates][1] = n;
        nstates++;
    }
}
static void on_bus_error(void *arg, uint32_t f) { berr_seen |= f; }

static const mcp_events_t ev = {on_rx, on_tx_done, on_state, on_bus_error};

void td_setup(void) {
    sim_mcp_init(&sim);
    memset(&dev, 0, sizeof(dev));
    dev.io.xfer = sim_mcp_xfer;
    dev.io.delay_us = sim_mcp_delay;
    dev.io.user = &sim;
    nrx = ntxd = nstates = 0;
    berr_seen = 0;
}

static mcp_config_t config(bool fd, int retry) {
    mcp_config_t c = {.osc_hz = 40000000, .fd = fd, .fail_retry_cnt = retry};
    TEST_ASSERT_EQUAL_INT(0, mcp_calc_nominal(c.osc_hz, 500000, 0, &c.nominal));
    if (fd)
        TEST_ASSERT_EQUAL_INT(0, mcp_calc_data(c.osc_hz, 2000000, 0, &c.data));
    return c;
}

static void bring_up(bool fd, int retry, uint8_t mode) {
    mcp_config_t c = config(fd, retry);
    TEST_ASSERT_EQUAL_INT(0, mcp_reset(&dev, NULL));
    TEST_ASSERT_EQUAL_INT(0, mcp_configure(&dev, &c));
    TEST_ASSERT_EQUAL_INT(0, mcp_start(&dev, mode));
    TEST_ASSERT_EQUAL_INT(mode, sim_mcp_opmod(&sim));
}

/* Service until INT goes idle, as the worker task does. */
static void drain(void) {
    for (int i = 0; i < 64 && sim_mcp_int_asserted(&sim); i++)
        TEST_ASSERT(mcp_service(&dev, &ev, NULL) >= 0);
    TEST_ASSERT_FALSE(sim_mcp_int_asserted(&sim));
}

static mcp_frame_t frame(uint32_t id, bool ide, uint8_t dlc) {
    mcp_frame_t f = {.id = id, .ide = ide, .dlc = dlc};
    f.len = mcp_dlc_to_len(dlc);
    for (int i = 0; i < f.len; i++)
        f.data[i] = (uint8_t)(id + i * 7);
    return f;
}

static void assert_same(const mcp_frame_t *a, const mcp_frame_t *b) {
    TEST_ASSERT_EQUAL_HEX32(a->id, b->id);
    TEST_ASSERT_EQUAL_INT(a->ide, b->ide);
    TEST_ASSERT_EQUAL_INT(a->fdf, b->fdf);
    TEST_ASSERT_EQUAL_INT(a->brs, b->brs);
    TEST_ASSERT_EQUAL_INT(a->dlc, b->dlc);
    TEST_ASSERT_EQUAL_INT(a->len, b->len);
    TEST_ASSERT_EQUAL_MEM(a->data, b->data, a->len);
}

static void set_trec_quietly(uint32_t trec) {
    for (int i = 0; i < 4; i++)
        sim.sfr[MCP_REG_TREC + i] = (uint8_t)(trec >> (8 * i));
}

/* ---------------------------------------------------------------- */

TEST(crc16_matches_the_chip_polynomial) {
    /* CRC-16 poly 0x8005, init 0xffff, no reflection: CRC-16/CMS. */
    TEST_ASSERT_EQUAL_HEX32(0xaee7,
                            mcp_crc16(0xffff, (const uint8_t *)"123456789", 9));
}

TEST(bit_timing_matches_the_microchip_40mhz_values) {
    mcp_timing_t t;
    TEST_ASSERT_EQUAL_INT(0, mcp_calc_nominal(40000000, 500000, 0, &t));
    TEST_ASSERT_EQUAL_INT(1, t.brp);
    TEST_ASSERT_EQUAL_INT(63, t.tseg1);
    TEST_ASSERT_EQUAL_INT(16, t.tseg2);
    TEST_ASSERT_EQUAL_INT(16, t.sjw);
    TEST_ASSERT_EQUAL_INT(0, mcp_calc_nominal(40000000, 1000000, 0, &t));
    TEST_ASSERT_EQUAL_INT(31, t.tseg1);
    TEST_ASSERT_EQUAL_INT(8, t.tseg2);
    TEST_ASSERT_EQUAL_INT(0, mcp_calc_nominal(40000000, 125000, 0, &t));
    TEST_ASSERT_EQUAL_INT(1, t.brp);
    TEST_ASSERT_EQUAL_INT(255, t.tseg1);
    TEST_ASSERT_EQUAL_INT(64, t.tseg2);
    TEST_ASSERT_EQUAL_INT(0, mcp_calc_nominal(40000000, 10000, 0, &t));
    TEST_ASSERT_EQUAL_INT(40000000, t.brp * 10000 * (1 + t.tseg1 + t.tseg2));
    TEST_ASSERT_EQUAL_INT(0, mcp_calc_data(40000000, 2000000, 0, &t));
    TEST_ASSERT_EQUAL_INT(1, t.brp);
    TEST_ASSERT_EQUAL_INT(15, t.tseg1);
    TEST_ASSERT_EQUAL_INT(4, t.tseg2);
    TEST_ASSERT_EQUAL_INT(0, mcp_calc_data(40000000, 8000000, 0, &t));
    TEST_ASSERT_EQUAL_INT(5, 1 + t.tseg1 + t.tseg2);
    TEST_ASSERT_EQUAL_INT(0, mcp_calc_nominal(20000000, 500000, 0, &t));
    TEST_ASSERT_EQUAL_INT(40, 1 + t.tseg1 + t.tseg2);
    /* 3 Mbit/s does not divide 40 MHz into a usable quantum count. */
    TEST_ASSERT_EQUAL_INT(MCP_EINVAL, mcp_calc_data(40000000, 3000000, 0, &t));
}

TEST(configure_writes_the_500k_register_value_microchip_lists) {
    bring_up(false, -1, MCP_MODE_CAN2_0);
    TEST_ASSERT_EQUAL_HEX32(0x003e0f0f, sim_mcp_reg(&sim, MCP_REG_NBTCFG));
}

/* Every data rate offered: the exact rate, the registers it becomes, and a
 * delay compensation offset at the sample point. */
TEST(fd_data_rates_give_these_registers) {
    static const struct {
        uint32_t rate, dbtcfg, tdco;
    } want[] = {
        {1000000, 0x001e0707, 32}, /* 40 quanta, sampled at 80% */
        {2000000, 0x000e0303, 16}, /* 20, 80% */
        {4000000, 0x00060101, 8},  /* 10, 80% */
        {5000000, 0x00040101, 6},  /* 8, 75% */
        {8000000, 0x00020000, 4},  /* 5, 80% */
    };
    for (unsigned i = 0; i < sizeof(want) / sizeof(want[0]); i++) {
        td_setup();
        mcp_config_t c = config(true, -1);
        TEST_ASSERT_EQUAL_INT(
            0, mcp_calc_data(c.osc_hz, want[i].rate, 0, &c.data));
        TEST_ASSERT_EQUAL_INT(c.osc_hz, want[i].rate * c.data.brp *
                                            (1 + c.data.tseg1 + c.data.tseg2));
        TEST_ASSERT_EQUAL_INT(0, mcp_reset(&dev, NULL));
        TEST_ASSERT_EQUAL_INT(0, mcp_configure(&dev, &c));
        TEST_ASSERT_EQUAL_HEX32(want[i].dbtcfg,
                                sim_mcp_reg(&sim, MCP_REG_DBTCFG));
        TEST_ASSERT_EQUAL_HEX32(0x00020000 | want[i].tdco << 8,
                                sim_mcp_reg(&sim, MCP_REG_TDC));
    }
}

TEST(reset_finds_the_chip_and_reads_devid) {
    uint32_t devid = 0;
    TEST_ASSERT_EQUAL_INT(0, mcp_reset(&dev, &devid));
    TEST_ASSERT_EQUAL_HEX32(0x14, devid);
    TEST_ASSERT(sim.resets >= 2);
}

TEST(reset_reports_no_device_on_a_dead_bus) {
    sim.dead = true;
    TEST_ASSERT_EQUAL_INT(MCP_ENODEV, mcp_reset(&dev, NULL));
}

TEST(ram_layout_agrees_with_the_chip_classic_and_fd) {
    bring_up(false, -1, MCP_MODE_CAN2_0);
    TEST_ASSERT_EQUAL_INT(32, dev.rx_depth);
    TEST_ASSERT_EQUAL_INT(dev.tx_base, sim.fifo[1].base);
    TEST_ASSERT_EQUAL_INT(dev.rx_base, sim.fifo[2].base);
    TEST_ASSERT_EQUAL_INT(dev.rx_item, sim.fifo[2].item);
    TEST_ASSERT_EQUAL_INT(dev.rx_depth, sim.fifo[2].depth);

    td_setup();
    bring_up(true, -1, MCP_MODE_MIXED);
    TEST_ASSERT_EQUAL_INT(18, dev.rx_depth);
    TEST_ASSERT_EQUAL_INT(dev.tx_base, sim.fifo[1].base);
    TEST_ASSERT_EQUAL_INT(dev.tx_item, sim.fifo[1].item);
    TEST_ASSERT_EQUAL_INT(dev.rx_base, sim.fifo[2].base);
    TEST_ASSERT_EQUAL_INT(dev.rx_item, sim.fifo[2].item);
    TEST_ASSERT(dev.rx_base + dev.rx_depth * dev.rx_item <= MCP_RAM_SIZE);
}

TEST(internal_loopback_returns_standard_and_extended_frames) {
    bring_up(false, -1, MCP_MODE_INT_LOOPBACK);
    mcp_frame_t a = frame(0x7e0, false, 8), b = frame(0x18daf110, true, 3);
    uint32_t sa, sb;
    TEST_ASSERT_EQUAL_INT(0, mcp_tx_push(&dev, &a, &sa));
    TEST_ASSERT_EQUAL_INT(0, mcp_tx_push(&dev, &b, &sb));
    drain();
    TEST_ASSERT_EQUAL_INT(2, nrx);
    assert_same(&a, &rx[0]);
    assert_same(&b, &rx[1]);
    TEST_ASSERT_EQUAL_INT(2, ntxd);
    TEST_ASSERT_EQUAL_INT(sa, txd[0].seq);
    TEST_ASSERT_EQUAL_INT(sb, txd[1].seq);
    TEST_ASSERT(txd[0].ok && txd[1].ok);
    TEST_ASSERT_EQUAL_INT(0, dev.tx_inflight);
    TEST_ASSERT(rx[1].timestamp > rx[0].timestamp);
}

TEST(internal_loopback_carries_64_byte_fd_frames_with_brs) {
    bring_up(true, -1, MCP_MODE_INT_LOOPBACK);
    mcp_frame_t f = frame(0x123, false, 15);
    f.fdf = f.brs = true;
    TEST_ASSERT_EQUAL_INT(64, f.len);
    TEST_ASSERT_EQUAL_INT(0, mcp_tx_push(&dev, &f, NULL));
    drain();
    TEST_ASSERT_EQUAL_INT(1, nrx);
    assert_same(&f, &rx[0]);
}

TEST(fd_frames_are_refused_when_configured_classic) {
    bring_up(false, -1, MCP_MODE_CAN2_0);
    mcp_frame_t f = frame(0x123, false, 9);
    f.fdf = true;
    TEST_ASSERT_EQUAL_INT(MCP_EINVAL, mcp_tx_push(&dev, &f, NULL));
    f = frame(0x800, false, 1); /* 12-bit ID in a standard frame */
    TEST_ASSERT_EQUAL_INT(MCP_EINVAL, mcp_tx_push(&dev, &f, NULL));
}

TEST(frames_leave_in_the_order_they_were_queued) {
    bring_up(false, -1, MCP_MODE_CAN2_0);
    sim.hold_tx = true;
    int pushed = 0;
    while (pushed < 200) {
        mcp_frame_t f = frame(0x100 + pushed, false, 8);
        int ret = mcp_tx_push(&dev, &f, NULL);
        if (ret == MCP_ENOSPC) {
            TEST_ASSERT_EQUAL_INT(dev.tx_depth, dev.tx_inflight);
            sim_mcp_step(&sim);
            drain();
            continue;
        }
        TEST_ASSERT_EQUAL_INT(0, ret);
        pushed++;
    }
    sim_mcp_step(&sim);
    drain();
    TEST_ASSERT_EQUAL_INT(200, sim.nsent);
    TEST_ASSERT_EQUAL_INT(200, ntxd);
    for (int i = 0; i < 200; i++) {
        TEST_ASSERT_EQUAL_HEX32(0x100 + i, sim.sent[i].id);
        TEST_ASSERT_EQUAL_INT(i & MCP_SEQ_MASK, txd[i].seq);
        TEST_ASSERT(txd[i].ok);
    }
    TEST_ASSERT_EQUAL_INT(0, dev.stats.tef_resyncs);
}

/* A sent frame frees its TX slot before its transmit event is read. Refilling
 * those slots must not push more events than the TEF can hold. */
TEST(unread_transmit_events_hold_back_new_frames) {
    bring_up(false, -1, MCP_MODE_CAN2_0);
    int pushed = 0;
    for (int i = 0; i < 40; i++) { /* sent at once, never serviced */
        mcp_frame_t f = frame(i, false, 8);
        int ret = mcp_tx_push(&dev, &f, NULL);
        if (ret == MCP_ENOSPC)
            break;
        TEST_ASSERT_EQUAL_INT(0, ret);
        pushed++;
    }
    TEST_ASSERT_EQUAL_INT(dev.tef_depth, pushed);
    drain();
    TEST_ASSERT_EQUAL_INT(pushed, ntxd);
    TEST_ASSERT_EQUAL_INT(0, dev.tx_inflight);
    TEST_ASSERT_EQUAL_INT(0, dev.stats.tef_resyncs);
    mcp_frame_t f = frame(0x7f, false, 8);
    TEST_ASSERT_EQUAL_INT(0, mcp_tx_push(&dev, &f, NULL));
}

TEST(receive_fifo_wraps_without_loss_or_repeats) {
    bring_up(false, -1, MCP_MODE_CAN2_0);
    for (int batch = 0; batch < 10; batch++) {
        for (int i = 0; i < 13; i++) {
            mcp_frame_t f = frame(batch * 13 + i, false, i % 9);
            TEST_ASSERT(sim_mcp_receive(&sim, &f));
        }
        drain();
    }
    TEST_ASSERT_EQUAL_INT(130, nrx);
    for (int i = 0; i < 130; i++)
        TEST_ASSERT_EQUAL_HEX32(i, rx[i].id);
    TEST_ASSERT_EQUAL_INT(0, dev.stats.rx_tail_resyncs);
}

TEST(a_full_receive_fifo_counts_the_overflow) {
    bring_up(false, -1, MCP_MODE_CAN2_0);
    for (int i = 0; i < dev.rx_depth + 3; i++) {
        mcp_frame_t f = frame(i, false, 1);
        sim_mcp_receive(&sim, &f);
    }
    drain();
    TEST_ASSERT_EQUAL_INT(dev.rx_depth, nrx);
    TEST_ASSERT(dev.stats.rx_overflows >= 1);
}

TEST(a_corrupted_read_is_retried) {
    bring_up(false, -1, MCP_MODE_CAN2_0);
    uint32_t v;
    sim.corrupt_reads = 2;
    TEST_ASSERT_EQUAL_INT(0, mcp_read_u32(&dev, MCP_REG_NBTCFG, &v));
    TEST_ASSERT_EQUAL_HEX32(0x003e0f0f, v);
    TEST_ASSERT_EQUAL_INT(2, dev.stats.crc_retries);
    sim.corrupt_reads = MCP_CRC_READ_RETRIES;
    TEST_ASSERT_EQUAL_INT(MCP_EIO, mcp_read_u32(&dev, MCP_REG_NBTCFG, &v));
    TEST_ASSERT_EQUAL_INT(1, dev.stats.crc_failures);
}

TEST(received_objects_survive_a_corrupted_read) {
    bring_up(true, -1, MCP_MODE_MIXED);
    mcp_frame_t f = frame(0x555, false, 15);
    f.fdf = true;
    sim_mcp_receive(&sim, &f);
    sim.corrupt_reads = 1;
    drain();
    TEST_ASSERT_EQUAL_INT(1, nrx);
    assert_same(&f, &rx[0]);
}

TEST(a_tx_object_damaged_on_the_wire_is_rewritten_before_release) {
    bring_up(false, -1, MCP_MODE_CAN2_0);
    sim.hold_tx = true;
    mcp_frame_t f = frame(0x7df, false, 8);
    sim.corrupt_writes = 1; /* lands on the object write */
    TEST_ASSERT_EQUAL_INT(0, mcp_tx_push(&dev, &f, NULL));
    TEST_ASSERT_EQUAL_INT(1, sim.crc_writes_damaged);
    TEST_ASSERT_EQUAL_INT(1, dev.stats.write_crc_errs);
    sim_mcp_step(&sim);
    TEST_ASSERT_EQUAL_INT(1, sim.nsent);
    assert_same(&f, &sim.sent[0]);
}

TEST(a_tx_trigger_refused_by_write_safe_is_sent_again) {
    bring_up(false, -1, MCP_MODE_CAN2_0);
    mcp_frame_t f = frame(0x7df, false, 8);
    sim.corrupt_safe_writes = 1;
    TEST_ASSERT_EQUAL_INT(0, mcp_tx_push(&dev, &f, NULL));
    TEST_ASSERT_EQUAL_INT(1, sim.safe_writes_refused);
    TEST_ASSERT_EQUAL_INT(1, dev.stats.uinc_retries);
    TEST_ASSERT_EQUAL_INT(1, sim.nsent);
    drain();
    TEST_ASSERT_EQUAL_INT(1, ntxd);
}

TEST(a_refused_rx_release_does_not_repeat_the_frame) {
    bring_up(false, -1, MCP_MODE_CAN2_0);
    mcp_frame_t a = frame(1, false, 2), b = frame(2, false, 2);
    sim_mcp_receive(&sim, &a);
    sim_mcp_receive(&sim, &b);
    sim.corrupt_safe_writes = 1; /* the first UINC */
    drain();
    TEST_ASSERT_EQUAL_INT(2, nrx);
    TEST_ASSERT_EQUAL_HEX32(1, rx[0].id);
    TEST_ASSERT_EQUAL_HEX32(2, rx[1].id);
    TEST_ASSERT_EQUAL_INT(1, dev.stats.uinc_retries);
}

TEST(waiting_frames_are_read_in_batches_across_the_wrap) {
    for (int fd = 0; fd < 2; fd++) {
        td_setup();
        bring_up(fd, -1, fd ? MCP_MODE_MIXED : MCP_MODE_CAN2_0);
        int sent = 0;
        for (int round = 0; round < 6; round++) {
            for (int i = 0; i < dev.rx_depth - 1; i++) {
                mcp_frame_t f = frame(sent, false, fd ? 15 : 8);
                f.fdf = fd;
                TEST_ASSERT(sim_mcp_receive(&sim, &f));
                sent++;
            }
            int before = sim.xfers;
            drain();
            /* One at a time costs four transfers a frame. */
            TEST_ASSERT(sim.xfers - before < 3 * dev.rx_depth);
        }
        TEST_ASSERT_EQUAL_INT(sent, nrx);
        for (int i = 0; i < sent; i++) {
            mcp_frame_t f = frame(i, false, fd ? 15 : 8);
            f.fdf = fd;
            assert_same(&f, &rx[i]);
        }
        TEST_ASSERT_EQUAL_INT(0, dev.stats.rx_tail_resyncs);
    }
}

TEST(refused_releases_inside_a_batch_do_not_repeat_frames) {
    for (int refused = 1; refused <= 20; refused++) {
        td_setup();
        bring_up(false, -1, MCP_MODE_CAN2_0);
        for (int i = 0; i < dev.rx_depth; i++) {
            mcp_frame_t f = frame(i, false, 8);
            sim_mcp_receive(&sim, &f);
        }
        sim.corrupt_safe_writes = refused;
        drain();
        TEST_ASSERT_EQUAL_INT(dev.rx_depth, nrx);
        for (int i = 0; i < nrx; i++)
            TEST_ASSERT_EQUAL_HEX32(i, rx[i].id);
        TEST_ASSERT_EQUAL_INT(refused, dev.stats.uinc_retries);
        TEST_ASSERT_EQUAL_INT(0, dev.stats.rx_tail_resyncs);
    }
}

TEST(a_batch_stops_at_objects_left_from_the_last_lap) {
    bring_up(false, -1, MCP_MODE_CAN2_0);
    int sent = 0;
    for (; sent < dev.rx_depth; sent++) { /* fill RAM with old objects */
        mcp_frame_t f = frame(sent, false, 8);
        sim_mcp_receive(&sim, &f);
    }
    drain();
    sim.false_half_full = true;
    for (int i = 0; i < 3; i++, sent++) {
        mcp_frame_t f = frame(sent, false, 8);
        sim_mcp_receive(&sim, &f);
    }
    drain();
    TEST_ASSERT_EQUAL_INT(sent, nrx);
    for (int i = 0; i < nrx; i++)
        TEST_ASSERT_EQUAL_HEX32(i, rx[i].id);
}

TEST(a_stale_transmit_event_is_retried_not_misreported) {
    bring_up(false, -1, MCP_MODE_INT_LOOPBACK);
    mcp_frame_t f = frame(0x10, false, 1);
    TEST_ASSERT_EQUAL_INT(0, mcp_tx_push(&dev, &f, NULL));
    drain();
    /* First TEF: RAM is written immediately. Second: flagged first, RAM
     * written one read later. */
    sim.tef_stale_reads = 1;
    f.id = 0x11;
    TEST_ASSERT_EQUAL_INT(0, mcp_tx_push(&dev, &f, NULL));
    for (int i = 0; i < 8; i++)
        mcp_service(&dev, &ev, NULL);
    TEST_ASSERT_EQUAL_INT(2, ntxd);
    TEST_ASSERT_EQUAL_INT(0, txd[0].seq);
    TEST_ASSERT_EQUAL_INT(1, txd[1].seq);
    TEST_ASSERT_EQUAL_INT(1, dev.stats.tef_stale);
    TEST_ASSERT_EQUAL_INT(0, dev.stats.tef_resyncs);
    TEST_ASSERT_EQUAL_INT(0, dev.tx_inflight);
}

TEST(one_shot_failure_fails_everything_queued_then_recovers) {
    bring_up(false, 0, MCP_MODE_CAN2_0);
    sim.bus = SIM_BUS_NACK;
    for (int i = 0; i < 3; i++) {
        mcp_frame_t f = frame(0x200 + i, false, 1);
        TEST_ASSERT_EQUAL_INT(0, mcp_tx_push(&dev, &f, NULL));
    }
    drain();
    TEST_ASSERT_EQUAL_INT(3, ntxd);
    for (int i = 0; i < 3; i++)
        TEST_ASSERT_FALSE(txd[i].ok);
    TEST_ASSERT_EQUAL_INT(0, dev.tx_inflight);
    TEST_ASSERT(berr_seen & MCP_BERR_BIT);

    sim.bus = SIM_BUS_ACK;
    mcp_frame_t f = frame(0x300, false, 1);
    uint32_t seq;
    TEST_ASSERT_EQUAL_INT(0, mcp_tx_push(&dev, &f, &seq));
    drain();
    TEST_ASSERT_EQUAL_INT(4, ntxd);
    TEST_ASSERT(txd[3].ok);
    TEST_ASSERT_EQUAL_INT(seq, txd[3].seq);
    TEST_ASSERT_EQUAL_HEX32(0x300, sim.sent[sim.nsent - 1].id);
}

TEST(bus_off_parks_the_chip_until_recover) {
    bring_up(false, -1, MCP_MODE_CAN2_0);
    sim.hold_tx = true;
    mcp_frame_t f = frame(0x123, false, 2);
    TEST_ASSERT_EQUAL_INT(0, mcp_tx_push(&dev, &f, NULL));
    sim_mcp_set_trec(&sim, MCP_TREC_TXBO | (255u << 8));
    drain();
    TEST_ASSERT_EQUAL_INT(1, nstates);
    TEST_ASSERT_EQUAL_INT(MCP_STATE_ACTIVE, states[0][0]);
    TEST_ASSERT_EQUAL_INT(MCP_STATE_BUS_OFF, states[0][1]);
    TEST_ASSERT_EQUAL_INT(MCP_MODE_CONFIG, sim_mcp_opmod(&sim));
    TEST_ASSERT_EQUAL_INT(1, ntxd);
    TEST_ASSERT_FALSE(txd[0].ok);
    TEST_ASSERT_EQUAL_INT(MCP_EINVAL, mcp_tx_push(&dev, &f, NULL));
    TEST_ASSERT_EQUAL_INT(0, dev.stats.mode_restores);

    TEST_ASSERT_EQUAL_INT(0, mcp_recover(&dev, &ev, NULL));
    TEST_ASSERT_EQUAL_INT(MCP_MODE_CAN2_0, sim_mcp_opmod(&sim));
    TEST_ASSERT_EQUAL_INT(2, nstates);
    TEST_ASSERT_EQUAL_INT(MCP_STATE_ACTIVE, states[1][1]);
    sim.hold_tx = false;
    TEST_ASSERT_EQUAL_INT(0, mcp_tx_push(&dev, &f, NULL));
    drain();
    TEST_ASSERT_EQUAL_INT(2, ntxd);
    TEST_ASSERT(txd[1].ok);
}

TEST(warning_clears_back_to_active_without_an_interrupt) {
    bring_up(false, -1, MCP_MODE_CAN2_0);
    sim_mcp_set_trec(&sim, MCP_TREC_EWARN | MCP_TREC_TXWARN | (100u << 8));
    drain();
    TEST_ASSERT_EQUAL_INT(MCP_STATE_WARNING, dev.state);
    set_trec_quietly(0); /* the chip raises no CERRIF going down */
    TEST_ASSERT_FALSE(sim_mcp_int_asserted(&sim));
    TEST_ASSERT_EQUAL_INT(0, mcp_service(&dev, &ev, NULL));
    TEST_ASSERT_EQUAL_INT(MCP_STATE_ACTIVE, dev.state);
    TEST_ASSERT_EQUAL_INT(2, nstates);
}

TEST(a_system_error_is_counted_and_the_mode_put_back) {
    bring_up(false, -1, MCP_MODE_CAN2_0);
    sim_mcp_inject_serr(&sim);
    TEST_ASSERT_EQUAL_INT(MCP_MODE_RESTRICTED, sim_mcp_opmod(&sim));
    drain();
    TEST_ASSERT_EQUAL_INT(MCP_MODE_CAN2_0, sim_mcp_opmod(&sim));
    TEST_ASSERT_EQUAL_INT(1, dev.stats.serr);
    TEST_ASSERT_EQUAL_INT(1, dev.stats.mode_restores);
}

/* n frames waiting in the receive FIFO, the ones in the mask damaged. */
static void receive_damaged(int n, uint32_t mask, bool double_bit, int word) {
    for (int i = 0; i < n; i++) {
        mcp_frame_t f = frame(0x100 + i, false, 8);
        TEST_ASSERT(sim_mcp_receive(&sim, &f));
        if (mask & (1u << i))
            sim_mcp_damage_ram(
                &sim, (uint16_t)(dev.rx_base + i * dev.rx_item + 4 * word),
                double_bit);
    }
}

TEST(a_damaged_received_frame_is_dropped_and_its_neighbours_kept) {
    for (int dbl = 0; dbl < 2; dbl++) {
        /* any word: ID, flags, timestamp, data */
        for (int word = 0; word < 5; word++) {
            td_setup();
            bring_up(false, -1, MCP_MODE_CAN2_0);
            receive_damaged(20, 1u << 0 | 1u << 7 | 1u << 8 | 1u << 19, dbl,
                            word);
            drain();
            TEST_ASSERT_EQUAL_INT(16, nrx);
            TEST_ASSERT_EQUAL_INT(4, dev.stats.rx_ecc_dropped);
            for (int i = 0, k = 0; i < 20; i++) {
                if (i == 0 || i == 7 || i == 8 || i == 19)
                    continue;
                mcp_frame_t f = frame(0x100 + i, false, 8);
                assert_same(&f, &rx[k++]);
            }
            TEST_ASSERT(dbl ? dev.stats.ecc_ded > 0 : dev.stats.ecc_sec > 0);
        }
    }
}

TEST(a_damaged_frame_to_send_is_rewritten_and_goes_out_intact) {
    for (int word = 0; word < 4; word++) {
        td_setup();
        bring_up(false, -1, MCP_MODE_CAN2_0);
        sim.hold_tx = true;
        mcp_frame_t f[3];
        for (int i = 0; i < 3; i++) {
            f[i] = frame(0x200 + i, false, 8);
            TEST_ASSERT_EQUAL_INT(0, mcp_tx_push(&dev, &f[i], NULL));
        }
        sim_mcp_damage_ram(
            &sim, (uint16_t)(dev.tx_base + dev.tx_item + 4 * word), true);
        sim_mcp_step(&sim);
        TEST_ASSERT_EQUAL_INT(1, sim.nsent);
        TEST_ASSERT_EQUAL_INT(MCP_MODE_RESTRICTED, sim_mcp_opmod(&sim));
        drain();
        TEST_ASSERT_EQUAL_INT(MCP_MODE_CAN2_0, sim_mcp_opmod(&sim));
        sim_mcp_step(&sim);
        drain();
        TEST_ASSERT_EQUAL_INT(3, sim.nsent);
        TEST_ASSERT_EQUAL_INT(3, ntxd);
        for (int i = 0; i < 3; i++) {
            assert_same(&f[i], &sim.sent[i]);
            TEST_ASSERT(txd[i].ok);
        }
        TEST_ASSERT_EQUAL_INT(1, dev.stats.tx_ecc_repairs);
    }
}

TEST(a_frame_that_left_damaged_is_reported_as_failed) {
    bring_up(false, -1, MCP_MODE_CAN2_0);
    sim.hold_tx = true;
    for (int i = 0; i < 3; i++) {
        mcp_frame_t f = frame(0x200 + i, false, 8);
        TEST_ASSERT_EQUAL_INT(0, mcp_tx_push(&dev, &f, NULL));
    }
    sim_mcp_damage_ram(&sim, (uint16_t)(dev.tx_base + dev.tx_item + 8), false);
    sim_mcp_step(&sim);
    drain();
    TEST_ASSERT_EQUAL_INT(3, ntxd);
    TEST_ASSERT(txd[0].ok);
    TEST_ASSERT_FALSE(txd[1].ok);
    TEST_ASSERT(txd[2].ok);
    /* The slot is not remembered as damaged when it is used again. */
    sim.hold_tx = false;
    for (int i = 0; i < 20; i++) {
        mcp_frame_t f = frame(0x300 + i, false, 8);
        TEST_ASSERT_EQUAL_INT(0, mcp_tx_push(&dev, &f, NULL));
        drain();
        TEST_ASSERT(txd[3 + i].ok);
    }
}

TEST(a_transmit_slot_that_stays_bad_fails_the_queue_and_does_not_hang) {
    bring_up(false, -1, MCP_MODE_CAN2_0);
    sim.hold_tx = true;
    for (int i = 0; i < 2; i++) {
        mcp_frame_t f = frame(0x200 + i, false, 8);
        TEST_ASSERT_EQUAL_INT(0, mcp_tx_push(&dev, &f, NULL));
    }
    mcp_frame_t in = frame(0x7e8, false, 8);
    TEST_ASSERT(sim_mcp_receive(&sim, &in));
    sim.stuck_word = (dev.tx_base + 8) / 4;
    sim_mcp_damage_ram(&sim, (uint16_t)(dev.tx_base + 8), true);
    for (int i = 0; i < 8; i++) {
        sim_mcp_step(&sim);
        drain();
    }
    TEST_ASSERT_EQUAL_INT(0, sim.nsent);
    TEST_ASSERT_EQUAL_INT(2, ntxd);
    TEST_ASSERT_FALSE(txd[0].ok || txd[1].ok);
    TEST_ASSERT_EQUAL_INT(1, dev.stats.tx_ecc_failures);
    TEST_ASSERT_EQUAL_INT(1, nrx); /* what was received is kept */
    TEST_ASSERT_EQUAL_INT(MCP_MODE_CAN2_0, sim_mcp_opmod(&sim));
    /* The cell recovers: sending works again. */
    sim.stuck_word = -1;
    mcp_frame_t f = frame(0x210, false, 8);
    TEST_ASSERT_EQUAL_INT(0, mcp_tx_push(&dev, &f, NULL));
    sim_mcp_step(&sim);
    drain();
    TEST_ASSERT(txd[2].ok);
}

TEST(a_damaged_transmit_event_still_completes_its_frame) {
    bring_up(false, -1, MCP_MODE_CAN2_0);
    for (int i = 0; i < 3; i++) {
        mcp_frame_t f = frame(0x200 + i, false, 8);
        TEST_ASSERT_EQUAL_INT(0, mcp_tx_push(&dev, &f, NULL));
    }
    /* Sequence number bits in the second event. */
    uint16_t off = (uint16_t)(dev.tef_base + MCP_TEFOBJ_SIZE + 4);
    sim_mcp_damage_ram(&sim, off, true);
    sim.ram[off + 1] ^= 0xfe;
    drain();
    TEST_ASSERT_EQUAL_INT(3, ntxd);
    for (int i = 0; i < 3; i++) {
        TEST_ASSERT_EQUAL_INT(i, txd[i].seq);
        TEST_ASSERT(txd[i].ok);
    }
}

TEST(a_damaged_fd_frame_is_repaired_whole) {
    bring_up(true, -1, MCP_MODE_MIXED);
    sim.hold_tx = true;
    mcp_frame_t f = frame(0x123, false, 15);
    f.fdf = f.brs = true;
    TEST_ASSERT_EQUAL_INT(0, mcp_tx_push(&dev, &f, NULL));
    sim_mcp_damage_ram(&sim, (uint16_t)(dev.tx_base + 8 + 60), true);
    sim_mcp_step(&sim);
    TEST_ASSERT_EQUAL_INT(0, sim.nsent);
    drain();
    sim_mcp_step(&sim);
    drain();
    TEST_ASSERT_EQUAL_INT(1, sim.nsent);
    assert_same(&f, &sim.sent[0]);
    TEST_ASSERT(txd[0].ok);
}

TEST(bus_errors_map_to_twai_style_flags) {
    bring_up(false, -1, MCP_MODE_CAN2_0);
    sim_mcp_inject_bus_error(&sim, MCP_BDIAG1_NACKERR | MCP_BDIAG1_DSTUFERR);
    drain();
    TEST_ASSERT_EQUAL_HEX32(MCP_BERR_ACK | MCP_BERR_STUFF, berr_seen);
    TEST_ASSERT_EQUAL_HEX32(0, sim_mcp_reg(&sim, MCP_REG_BDIAG1));
}

TEST(listen_only_receives_and_the_chip_sends_nothing) {
    bring_up(false, -1, MCP_MODE_LISTENONLY);
    mcp_frame_t f = frame(0x7e8, false, 8);
    TEST_ASSERT(sim_mcp_receive(&sim, &f));
    drain();
    TEST_ASSERT_EQUAL_INT(1, nrx);
    TEST_ASSERT_EQUAL_INT(0, sim.nsent);
}

TEST(a_filter_passes_only_its_identifier) {
    bring_up(false, -1, MCP_MODE_CAN2_0);
    TEST_ASSERT_EQUAL_INT(0,
                          mcp_set_filter(&dev, 0, 0x7e8, 0x7ff, false, true));
    mcp_frame_t hit = frame(0x7e8, false, 1), miss = frame(0x7e9, false, 1);
    mcp_frame_t ext = frame(0x7e8, true, 1);
    TEST_ASSERT(sim_mcp_receive(&sim, &hit));
    TEST_ASSERT_FALSE(sim_mcp_receive(&sim, &miss));
    TEST_ASSERT_FALSE(sim_mcp_receive(&sim, &ext));
    TEST_ASSERT_EQUAL_INT(
        0, mcp_set_filter(&dev, 0, 0x18daf100, 0x1fffff00, true, true));
    mcp_frame_t e1 = frame(0x18daf110, true, 1),
                e2 = frame(0x18db3310, true, 1);
    TEST_ASSERT(sim_mcp_receive(&sim, &e1));
    TEST_ASSERT_FALSE(sim_mcp_receive(&sim, &e2));
    drain();
    TEST_ASSERT_EQUAL_INT(2, nrx);
}

TEST(stop_fails_what_is_queued_and_start_works_again) {
    bring_up(false, -1, MCP_MODE_CAN2_0);
    sim.hold_tx = true;
    mcp_frame_t f = frame(0x1, false, 1);
    TEST_ASSERT_EQUAL_INT(0, mcp_tx_push(&dev, &f, NULL));
    TEST_ASSERT_EQUAL_INT(0, mcp_tx_push(&dev, &f, NULL));
    TEST_ASSERT_EQUAL_INT(0, mcp_stop(&dev, &ev, NULL));
    TEST_ASSERT_EQUAL_INT(MCP_MODE_CONFIG, sim_mcp_opmod(&sim));
    TEST_ASSERT_EQUAL_INT(2, ntxd);
    TEST_ASSERT_FALSE(txd[0].ok || txd[1].ok);
    sim_mcp_step(&sim);
    TEST_ASSERT_EQUAL_INT(0, sim.nsent);

    sim.hold_tx = false;
    TEST_ASSERT_EQUAL_INT(0, mcp_start(&dev, MCP_MODE_INT_LOOPBACK));
    TEST_ASSERT_EQUAL_INT(0, mcp_tx_push(&dev, &f, NULL));
    drain();
    TEST_ASSERT_EQUAL_INT(1, nrx);
    TEST_ASSERT_EQUAL_INT(3, ntxd);
    TEST_ASSERT(txd[2].ok);
}

TEST(timing_can_be_changed_while_stopped_only) {
    bring_up(false, -1, MCP_MODE_CAN2_0);
    mcp_timing_t t;
    TEST_ASSERT_EQUAL_INT(0, mcp_calc_nominal(40000000, 250000, 0, &t));
    TEST_ASSERT_EQUAL_INT(MCP_EINVAL, mcp_set_timing(&dev, &t, NULL));
    TEST_ASSERT_EQUAL_INT(0, mcp_stop(&dev, &ev, NULL));
    TEST_ASSERT_EQUAL_INT(0, mcp_set_timing(&dev, &t, NULL));
    /* 250k: BRP 1, TSEG1 127, TSEG2 32, SJW 32 */
    TEST_ASSERT_EQUAL_HEX32(0x007e1f1f, sim_mcp_reg(&sim, MCP_REG_NBTCFG));
}
