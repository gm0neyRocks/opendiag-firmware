// SPDX-License-Identifier: GPL-3.0-only
//
// Simulated MCP2518FD behind an SPI transfer function, for driving the
// portable mcp251xfd core on the host. It models what the core relies on:
// the SPI instruction set with CRC (byte counts for registers, word counts
// for RAM), message RAM and its FIFO layout, TX FIFO / TEF / RX FIFO
// behaviour, filters, modes and interrupt flags. Fault injection covers the
// errata the core works around: corrupted reads, corrupted writes (refused
// by WRITE_SAFE, flagged by WRITE_CRC), stale TEF objects, system errors
// and ECC errors.

#ifndef SIM_MCP251XFD_H
#define SIM_MCP251XFD_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "mcp251xfd_core.h"

#define SIM_MAX_SENT 256

typedef struct {
    uint16_t base;
    uint8_t depth, item;
    uint8_t head, tail, count;
    uint8_t
        sticky; // FIFOSTA flags that latch: TXABT TXLARB TXERR TXATIF RXOVIF
    bool txreq;
} sim_fifo_t;

typedef enum { SIM_BUS_ACK, SIM_BUS_NACK } sim_bus_t;

typedef struct {
    uint8_t sfr[0x300];
    uint8_t ram[2048];
    uint8_t spec[0x18];
    sim_fifo_t fifo[32]; // 0 = TXQ, 1..31
    sim_fifo_t tef;
    uint32_t tbc;
    uint8_t bad_word[512]; // RAM words with an ECC error: 1 single, 2 double

    // Behaviour knobs and fault injection
    sim_bus_t bus;
    bool hold_tx;            // keep TXREQ pending until sim_mcp_step()
    int corrupt_reads;       // next N READ_CRC responses get a flipped bit
    int corrupt_writes;      // next N WRITE_CRC / WRITE_SAFE arrive damaged
    int corrupt_safe_writes; // next N WRITE_SAFE only arrive damaged
    int tef_stale_reads;     // next TEF object reads N times as old RAM
    bool false_half_full;    // RX half-full flag set with fewer waiting
    int stuck_word;          // RAM word that rewriting does not fix, or -1
    bool dead;               // MISO stuck: every read returns 0xff

    // Stale TEF object waiting to land in RAM
    bool tef_pending;
    uint16_t tef_pending_off;
    uint8_t tef_pending_obj[8];
    int tef_pending_left;

    // What went onto the "bus"
    mcp_frame_t sent[SIM_MAX_SENT];
    int nsent;

    // Counters for assertions
    int resets;
    int xfers;
    int safe_writes_refused;
    int crc_writes_damaged;
    int mode_requests;
} sim_mcp_t;

void sim_mcp_init(sim_mcp_t *sim);
int sim_mcp_xfer(void *user, const uint8_t *tx, uint8_t *rx, size_t len);
void sim_mcp_delay(void *user, uint32_t us);

// Process TXREQ on the TX FIFOs (used with hold_tx).
void sim_mcp_step(sim_mcp_t *sim);
// A frame arrives from the bus; returns false if it was not stored.
bool sim_mcp_receive(sim_mcp_t *sim, const mcp_frame_t *frame);
// Error counters and flags; raises CERRIF.
void sim_mcp_set_trec(sim_mcp_t *sim, uint32_t trec);
void sim_mcp_inject_serr(sim_mcp_t *sim);
// Damage the RAM word at this offset, as a bit error in the cell would. Reads
// of it and frames sent from it then behave as seen on an MCP2518FD.
void sim_mcp_damage_ram(sim_mcp_t *sim, uint16_t off, bool double_bit);
void sim_mcp_inject_bus_error(sim_mcp_t *sim, uint32_t bdiag1);

bool sim_mcp_int_asserted(sim_mcp_t *sim);
uint8_t sim_mcp_opmod(sim_mcp_t *sim);
uint32_t sim_mcp_reg(sim_mcp_t *sim, uint16_t addr);

#endif
