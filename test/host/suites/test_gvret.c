/* SPDX-License-Identifier: GPL-3.0-only */
/**
 * @file test_gvret.c
 * @brief The GVRET front-end, and the claims on two CAN ports behind it.
 *
 * Built for a board with both ports (fixtures/board_can1_mcp251xfd). The byte
 * sequences are the ones SavvyCAN sends and parses.
 */
#include <string.h>

#include "td_test.h"

#include "freertos/semphr.h"
#include "freertos/task.h"

#include "fake_can1_bus.h"
#include "fake_can_bus.h"
#include "fake_clock.h"
#include "fake_led.h"
#include "fake_port.h"

#include "gvret.h"
#include "vif.h"

static comm_port_id_t port;
static const vif_frontend_t *fe;

#define OUT ((const uint8_t *)fake_port_text(0))

static void feed(const void *data, size_t len) {
    fake_port_reset();
    fe->feed(data, len);
}
#define FEED(...)                                                              \
    do {                                                                       \
        const uint8_t b[] = {__VA_ARGS__};                                     \
        feed(b, sizeof(b));                                                    \
    } while (0)
#define EXPECT(...)                                                            \
    do {                                                                       \
        const uint8_t e[] = {__VA_ARGS__};                                     \
        TEST_ASSERT_EQUAL_INT((int)sizeof(e), (int)fake_port_len(0));          \
        TEST_ASSERT_EQUAL_INT(0, memcmp(e, OUT, sizeof(e)));                   \
    } while (0)

/* SETUP_CANBUS as SavvyCAN sends it, trailing zero included. */
static void setup(uint32_t bus0, uint32_t bus1) {
    uint8_t b[11] = {0xF1, 5};
    memcpy(&b[2], &bus0, 4);
    memcpy(&b[6], &bus1, 4);
    feed(b, sizeof(b));
}

void td_setup(void) {
    static bool once;
    if (!once) {
        TEST_ASSERT_EQUAL_INT(ESP_OK, comm_iface_init());
        fake_port_register_all();
        port = fake_port_id(0);
        gvret_register();
        once = true;
    }
    TEST_ASSERT_EQUAL_INT(ESP_OK, vif_init());
    fake_clock_reset();
    fake_led_reset();
    fake_can_reset();
    fake_can1_reset();
    fake_port_reset();
    if (!vif_frontend_find("gvret"))
        gvret_register();
    fe = vif_frontend_find("gvret");
    TEST_ASSERT(fe != NULL);
    TEST_ASSERT_TRUE(gvret_set_data_rate(2000000));

    idf_stub_set_created_task(xTaskGetCurrentTaskHandle());
    TEST_ASSERT_EQUAL_INT(ESP_OK, vif_link_start(fe));
    vif_shell_bind();
    vif_link_set_port(port);
    TEST_ASSERT_TRUE(fe->start());
}

void td_teardown(void) {
    TEST_ASSERT_EQUAL_INT(ESP_OK, vif_bus_release_all(VIF_OWNER_LINK));
    TEST_ASSERT_EQUAL_INT(ESP_OK, vif_bus_release_all(VIF_OWNER_SHELL));
    TEST_ASSERT_EQUAL_INT(0, idf_stub_lock_balance());
}

/* ------------------------------------------------------------------ *
 * Connecting
 * ------------------------------------------------------------------ */

TEST(starting_opens_both_ports_can1_with_fd) {
    TEST_ASSERT_TRUE(fake_can_is_up());
    TEST_ASSERT_EQUAL_INT(500000, fake_can_last_baud());
    TEST_ASSERT_FALSE(fake_can_last_listen_only());
    TEST_ASSERT_TRUE(fake_can1.open);
    TEST_ASSERT_EQUAL_INT(500000, fake_can1.cfg.bitrate);
    TEST_ASSERT_EQUAL_INT(2000000, fake_can1.cfg.data_bitrate);
    TEST_ASSERT_FALSE(fake_can1.cfg.listen_only);
}

TEST(savvycan_connect_sequence_is_answered) {
    FEED(0xE7, 0xE7, 0xF1, 0x0C, 0xF1, 0x06);
    EXPECT(0xF1, 12, 2, /* two buses */
           0xF1, 6, 1, 0x20, 0xA1, 0x07, 0, 1, 0x20, 0xA1, 0x07, 0);
    FEED(0xF1, 0x07);
    EXPECT(0xF1, 7, 0x6A, 0x02, 0x20, 0, 0, 0);
    FEED(0xF1, 0x01);
    TEST_ASSERT_EQUAL_INT(6, (int)fake_port_len(0));
    FEED(0xF1, 0x09);
    EXPECT(0xF1, 9, 0xDE, 0xAD);
    FEED(0xF1, 0x0D);
    TEST_ASSERT_EQUAL_INT(17, (int)fake_port_len(0));
}

TEST(a_port_that_does_not_open_is_reported_off_and_costs_only_itself) {
    TEST_ASSERT_EQUAL_INT(ESP_OK, vif_bus_release_all(VIF_OWNER_LINK));
    fake_can1.fail_open = true;
    TEST_ASSERT_TRUE(fe->start());
    FEED(0xF1, 0x06);
    TEST_ASSERT_EQUAL_INT(1, OUT[2]);
    TEST_ASSERT_EQUAL_INT(0, OUT[7]);
    TEST_ASSERT_TRUE(fake_can_is_up());
}

TEST(setup_changes_only_the_bus_that_differs) {
    int opens = fake_can1.opens, setups = fake_can_setup_count();
    setup(0xC0000000u | 250000, 0xC0000000u | 500000);
    TEST_ASSERT_EQUAL_INT(250000, fake_can_last_baud());
    TEST_ASSERT_EQUAL_INT(setups + 1, fake_can_setup_count());
    TEST_ASSERT_EQUAL_INT(opens, fake_can1.opens);

    setup(0xC0000000u | 250000, 0xE0000000u | 500000); /* listen-only */
    TEST_ASSERT_TRUE(fake_can1.cfg.listen_only);
    TEST_ASSERT_TRUE(fake_can1.open);
    TEST_ASSERT_EQUAL_INT(setups + 1, fake_can_setup_count());

    setup(0x80000000u | 250000, 0xC0000000u | 500000); /* bus 0 off */
    TEST_ASSERT_FALSE(fake_can_is_up());
    TEST_ASSERT_TRUE(fake_can1.open);
    TEST_ASSERT_FALSE(fake_can1.cfg.listen_only);
}

TEST(an_unsupported_rate_turns_the_bus_off_rather_than_guessing) {
    setup(0xC0000000u | 123456, 0xC0000000u | 500000);
    TEST_ASSERT_FALSE(fake_can_is_up());
    TEST_ASSERT_TRUE(fake_can1.open);
}

TEST(the_fd_rate_is_set_by_command_and_kept_through_a_speed_change) {
    FEED(0xF1, 21, 1, 3, 0x40, 0x4B, 0x4C, 0x00); /* 5 Mbit/s */
    TEST_ASSERT_EQUAL_INT(5000000, fake_can1.cfg.data_bitrate);
    setup(0xC0000000u | 500000, 0xC0000000u | 250000);
    TEST_ASSERT_EQUAL_INT(250000, fake_can1.cfg.bitrate);
    TEST_ASSERT_EQUAL_INT(5000000, fake_can1.cfg.data_bitrate);
    FEED(0xF1, 22);
    EXPECT(0xF1, 22, 2, 0, 0, 0, 0, 0, 3, 0x40, 0x4B, 0x4C, 0x00);
    FEED(0xF1, 21, 1, 0, 0, 0, 0, 0); /* off */
    TEST_ASSERT_EQUAL_INT(0, fake_can1.cfg.data_bitrate);
    FEED(0xF1, 21, 0, 3, 0x40, 0x4B, 0x4C, 0x00); /* CAN0 has none */
    TEST_ASSERT_TRUE(fake_can_is_up());
}

TEST(only_data_rates_the_controller_has_are_accepted) {
    TEST_ASSERT_FALSE(gvret_set_data_rate(8000000));
    TEST_ASSERT_EQUAL_INT(2000000, gvret_data_rate());
    TEST_ASSERT_TRUE(gvret_set_data_rate(0));
    TEST_ASSERT_EQUAL_INT(ESP_OK, vif_bus_release_all(VIF_OWNER_LINK));
    TEST_ASSERT_TRUE(fe->start());
    TEST_ASSERT_EQUAL_INT(0, fake_can1.cfg.data_bitrate);
}

/* ------------------------------------------------------------------ *
 * Traffic
 * ------------------------------------------------------------------ */

TEST(received_frames_carry_their_bus_and_time) {
    static const uint8_t d[] = {0x11, 0x22, 0x33};
    fake_can_stage_stale(0x7E8, 3, d);
    fake_can1_stage(0x18DAF110 | CAN_EFF_FLAG, d, 2, 0, 0x01020304);
    fake_port_reset();
    fe->poll();
    const uint8_t *o = OUT;
    TEST_ASSERT_EQUAL_INT(15 + 14, (int)fake_port_len(0));
    TEST_ASSERT_EQUAL_INT(0, o[1]);
    TEST_ASSERT_EQUAL_INT(0xE8, o[6]);
    TEST_ASSERT_EQUAL_INT(0x03, o[10]); /* bus 0, three bytes */
    static const uint8_t second[] = {0xF1, 0,    4,    3,    2,    1,    0x10,
                                     0xF1, 0xDA, 0x98, 0x12, 0x11, 0x22, 0};
    TEST_ASSERT_EQUAL_INT(0, memcmp(&o[15], second, sizeof(second)));
}

TEST(a_received_fd_frame_goes_out_whole) {
    uint8_t d[64];
    for (int i = 0; i < 64; i++)
        d[i] = (uint8_t)(i + 1);
    fake_can1_stage(0x123, d, 64, BUS_FD_FRAME | BUS_FD_BRS, 0);
    fake_port_reset();
    fe->poll();
    TEST_ASSERT_EQUAL_INT(12 + 64 + 1, (int)fake_port_len(0));
    TEST_ASSERT_EQUAL_INT(20, OUT[1]);
    TEST_ASSERT_EQUAL_INT(64 | 0x80, OUT[10]); /* with bit rate switch */
    TEST_ASSERT_EQUAL_INT(1, OUT[11]);
    TEST_ASSERT_EQUAL_INT(0, memcmp(d, &OUT[12], 64));

    fake_can1_stage(0x123, d, 12, BUS_FD_FRAME, 0);
    fake_port_reset();
    fe->poll();
    TEST_ASSERT_EQUAL_INT(12, OUT[10]);
}

TEST(neither_busy_bus_starves_the_other_and_none_is_lost) {
    static const uint8_t d[8] = {0};
    for (int i = 0; i < 100; i++) {
        fake_can_stage_stale(0x100, 8, d);
        fake_can1_stage(0x200, d, 8, 0, 0);
    }
    int seen[2] = {0};
    for (int round = 0; round < 4; round++) {
        fake_port_reset();
        fe->poll();
        for (size_t i = 0; i < fake_port_len(0); i += 20) {
            TEST_ASSERT_EQUAL_INT(0xF1, OUT[i]);
            seen[OUT[i + 10] >> 4]++;
        }
        if (round == 0) {
            TEST_ASSERT_EQUAL_INT(32, seen[0]);
            TEST_ASSERT_EQUAL_INT(32, seen[1]);
        }
    }
    TEST_ASSERT_EQUAL_INT(100, seen[0]);
    TEST_ASSERT_EQUAL_INT(100, seen[1]);
}

TEST(a_sent_frame_goes_to_the_bus_it_names) {
    FEED(0xF1, 0, 0xDF, 0x07, 0, 0, 0, 2, 0x01, 0x0D, 0);
    TEST_ASSERT_EQUAL_INT(1, fake_can_sent_count());
    TEST_ASSERT_EQUAL_INT(0x7DF, fake_can_sent(0)->id);
    TEST_ASSERT_EQUAL_INT(2, fake_can_sent(0)->dlc);
    TEST_ASSERT_EQUAL_INT(0x0D, fake_can_sent(0)->data[1]);
    FEED(0xF1, 0, 0xF1, 0x10, 0xDA, 0x98, 1, 1, 0xAA, 0); /* bit 31: extended */
    TEST_ASSERT_EQUAL_INT(1, fake_can_sent_count());
    TEST_ASSERT_EQUAL_INT(1, fake_can1.sends);
    TEST_ASSERT(fake_can1.last.id == (0x18DA10F1u | CAN_EFF_FLAG));
    TEST_ASSERT_EQUAL_INT(0, fake_can1.last.fd);
    FEED(0xF1, 0, 1, 0, 0, 0, 2, 0, 0); /* no bus 2 */
    TEST_ASSERT_EQUAL_INT(1, fake_can_sent_count());
    TEST_ASSERT_EQUAL_INT(1, fake_can1.sends);
}

TEST(a_frame_split_across_reads_is_put_back_together) {
    static const uint8_t f[] = {0xF1, 0, 0x23, 1, 0, 0, 0, 2, 0xF1, 0xE7, 0};
    for (size_t i = 0; i < sizeof(f); i++)
        feed(&f[i], 1);
    TEST_ASSERT_EQUAL_INT(1, fake_can_sent_count());
    TEST_ASSERT_EQUAL_INT(0xF1, fake_can_sent(0)->data[0]);
    TEST_ASSERT_EQUAL_INT(0xE7, fake_can_sent(0)->data[1]);
}

TEST(an_fd_frame_is_sent_with_its_rate_switch) {
    uint8_t f[2 + 6 + 64 + 1] = {0xF1, 20, 0x23, 1, 0, 0, 1, 64 | 0x80};
    f[8] = 0x5A;
    f[71] = 0xA5;
    feed(f, sizeof(f));
    TEST_ASSERT_EQUAL_INT(1, fake_can1.sends);
    TEST_ASSERT_EQUAL_INT(64, fake_can1.last.len);
    TEST_ASSERT_EQUAL_INT(BUS_FD_FRAME | BUS_FD_BRS, fake_can1.last.fd);
    TEST_ASSERT_EQUAL_INT(0x5A, fake_can1.last_data[0]);
    TEST_ASSERT_EQUAL_INT(0xA5, fake_can1.last_data[63]);
}

TEST(a_bad_length_does_not_overrun_and_the_parser_recovers) {
    FEED(0xF1, 0, 1, 0, 0, 0, 0, 0x0F, 0xF1, 0x09);
    EXPECT(0xF1, 9, 0xDE, 0xAD);
    FEED(0xF1, 20, 1, 0, 0, 0, 1, 0x7F, 0xF1, 0x09);
    EXPECT(0xF1, 9, 0xDE, 0xAD);
    TEST_ASSERT_EQUAL_INT(0, fake_can_sent_count() + fake_can1.sends);
}

TEST(a_dead_bus_is_waited_for_once_not_on_every_frame) {
    fake_can1.full = true;
    FEED(0xF1, 0, 1, 0, 0, 0, 1, 0, 0);
    TEST_ASSERT_EQUAL_INT(BUS_TX_WAIT_SHORT, fake_can1.last_flags);
    FEED(0xF1, 0, 1, 0, 0, 0, 1, 0, 0);
    TEST_ASSERT_EQUAL_INT(BUS_TX_NO_WAIT, fake_can1.last_flags);
    FEED(0xF1, 0, 1, 0, 0, 0, 0, 0, 0);
    TEST_ASSERT_EQUAL_INT(1, fake_can_sent_count());
    fake_can1.full = false;
    FEED(0xF1, 0, 1, 0, 0, 0, 1, 0, 0, 0xF1, 0, 1, 0, 0, 0, 1, 0, 0);
    TEST_ASSERT_EQUAL_INT(BUS_TX_WAIT_SHORT, fake_can1.last_flags);
}

TEST(after_lost_input_nothing_is_sent_until_the_client_pauses) {
    static const uint8_t flood[FAKE_PORT_RX_BUF + 1];
    uint8_t drain[64];
    static const uint8_t frame[] = {0xF1, 0, 1, 0, 0, 0, 0, 1, 0xAA, 0};
    feed(frame, 5); /* half a frame, then a hole */
    comm_port_rx(port, flood, sizeof(flood));
    TEST_ASSERT(comm_port_rx_dropped(port) > 0);
    feed(frame, sizeof(frame));
    fe->poll();
    feed(frame, sizeof(frame));
    TEST_ASSERT_EQUAL_INT(0, fake_can_sent_count());
    while (comm_port_read(port, drain, sizeof(drain), 0) > 0)
        ;
    fake_clock_advance_ms(150);
    fe->poll();
    feed(frame, sizeof(frame));
    TEST_ASSERT_EQUAL_INT(1, fake_can_sent_count());
}

/* ------------------------------------------------------------------ *
 * Claims on two CAN ports
 * ------------------------------------------------------------------ */

TEST(each_can_port_is_claimed_on_its_own) {
    const vif_bus_cfg_t cfg = {.bitrate = 250000};
    TEST_ASSERT_EQUAL_INT(ESP_OK, vif_bus_release_all(VIF_OWNER_LINK));
    TEST_ASSERT_EQUAL_INT(ESP_OK,
                          vif_bus_open(VIF_OWNER_LINK, VIF_BUS_CAN0, &cfg));
    /* The same port under its other name is still taken. */
    TEST_ASSERT(vif_bus_open(VIF_OWNER_SHELL, VIF_BUS_CAN, &cfg) != ESP_OK);
    TEST_ASSERT_EQUAL_INT(ESP_OK,
                          vif_bus_open(VIF_OWNER_SHELL, VIF_BUS_CAN1, &cfg));
    TEST_ASSERT_TRUE(fake_can_is_up() && fake_can1.open);
    TEST_ASSERT_EQUAL_INT(ESP_OK, vif_bus_release_all(VIF_OWNER_LINK));
    TEST_ASSERT_FALSE(fake_can_is_up());
    TEST_ASSERT_TRUE(fake_can1.open);
}

TEST(the_selected_port_is_what_a_one_bus_client_gets) {
    const vif_bus_cfg_t cfg = {.bitrate = 250000};
    TEST_ASSERT_EQUAL_INT(ESP_OK, vif_bus_release_all(VIF_OWNER_LINK));
    fake_can_reset();
    TEST_ASSERT_FALSE(vif_can_aux());
    TEST_ASSERT_EQUAL_INT(ESP_OK, vif_can_use_aux(true));
    TEST_ASSERT_EQUAL_INT(ESP_OK,
                          vif_bus_open(VIF_OWNER_SHELL, VIF_BUS_CAN, &cfg));
    TEST_ASSERT_TRUE(fake_can1.open);
    TEST_ASSERT_FALSE(fake_can_is_up());
    TEST_ASSERT_EQUAL_STRING("CAN1", vif_bus_name(VIF_BUS_CAN));
    /* Not while it is held: the claim would change buses under its owner. */
    TEST_ASSERT_EQUAL_INT(ESP_ERR_INVALID_STATE, vif_can_use_aux(false));
    TEST_ASSERT_EQUAL_INT(ESP_OK, vif_bus_release_all(VIF_OWNER_SHELL));
    TEST_ASSERT_EQUAL_INT(ESP_OK, vif_can_use_aux(false));
    TEST_ASSERT_FALSE(vif_can_aux());
}
