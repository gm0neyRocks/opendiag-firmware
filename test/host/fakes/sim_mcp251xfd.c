// SPDX-License-Identifier: GPL-3.0-only
//
// Simulated MCP2518FD. See sim_mcp251xfd.h.

#include "sim_mcp251xfd.h"

#include <string.h>

#include "mcp251xfd_regs.h"

static uint32_t rd32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) |
           ((uint32_t)p[3] << 24);
}

static void wr32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
    p[2] = (uint8_t)(v >> 16);
    p[3] = (uint8_t)(v >> 24);
}

static uint32_t sfr32(sim_mcp_t *s, uint16_t a) { return rd32(&s->sfr[a]); }
static void sfr_set32(sim_mcp_t *s, uint16_t a, uint32_t v) {
    wr32(&s->sfr[a], v);
}

static uint8_t opmod(sim_mcp_t *s) {
    return (uint8_t)MCP_FIELD_GET(MCP_CON_OPMOD_MASK, sfr32(s, MCP_REG_CON));
}

static void fifo_clear(sim_fifo_t *f) {
    f->head = f->tail = f->count = 0;
    f->sticky = 0;
    f->txreq = false;
}

static void set_opmod(sim_mcp_t *s, uint8_t mode) {
    uint32_t con = sfr32(s, MCP_REG_CON);
    uint8_t old = (uint8_t)MCP_FIELD_GET(MCP_CON_OPMOD_MASK, con);
    con =
        (con & ~MCP_CON_OPMOD_MASK) | MCP_FIELD_PREP(MCP_CON_OPMOD_MASK, mode);
    sfr_set32(s, MCP_REG_CON, con);
    if (old != mode) {
        sfr_set32(s, MCP_REG_INT, sfr32(s, MCP_REG_INT) | MCP_INT_MODIF);
    }
    if (mode == MCP_MODE_CONFIG) {
        // Configuration mode holds every FIFO in reset.
        for (int n = 0; n < 32; n++) {
            fifo_clear(&s->fifo[n]);
        }
        fifo_clear(&s->tef);
    }
}

static uint8_t payload_of(uint32_t con) {
    static const uint8_t pl[8] = {8, 12, 16, 20, 24, 32, 48, 64};
    return pl[MCP_FIELD_GET(MCP_FIFOCON_PLSIZE_MASK, con)];
}

// RAM allocation: TEF, TXQ, then FIFO 1..31 in order.
static void layout(sim_mcp_t *s) {
    uint32_t con = sfr32(s, MCP_REG_CON);
    uint16_t base = 0;
    memset(&s->tef, 0, sizeof(s->tef));
    if (con & MCP_CON_STEF) {
        uint32_t tc = sfr32(s, MCP_REG_TEFCON);
        s->tef.base = base;
        s->tef.depth = (uint8_t)(MCP_FIELD_GET(MCP_TEFCON_FSIZE_MASK, tc) + 1);
        s->tef.item = (uint8_t)(8 + ((tc & MCP_TEFCON_TEFTSEN) ? 4 : 0));
        base += s->tef.depth * s->tef.item;
    }
    for (int n = 0; n < 32; n++) {
        sim_fifo_t *f = &s->fifo[n];
        memset(f, 0, sizeof(*f));
        uint32_t fc = sfr32(s, MCP_REG_FIFOCON(n));
        if (n == 0 && !(con & MCP_CON_TXQEN)) {
            continue;
        }
        bool tx = n == 0 || (fc & MCP_FIFOCON_TXEN);
        f->depth = (uint8_t)(MCP_FIELD_GET(MCP_FIFOCON_FSIZE_MASK, fc) + 1);
        f->item = (uint8_t)(8 + payload_of(fc) +
                            (!tx && (fc & MCP_FIFOCON_RXTSEN) ? 4 : 0));
        f->base = base;
        if (base + f->depth * f->item > MCP_RAM_SIZE) {
            f->depth = 0; // does not fit: unusable (the driver never uses it)
            continue;
        }
        base += f->depth * f->item;
    }
}

void sim_mcp_init(sim_mcp_t *s) {
    memset(s, 0, sizeof(*s));
    sfr_set32(s, MCP_REG_CON, 0x04980760);
    for (int n = 0; n < 32; n++) {
        sfr_set32(s, MCP_REG_FIFOCON(n), 0x00600000);
    }
    wr32(&s->spec[MCP_REG_OSC - 0xe00], 0x00000460);
    wr32(&s->spec[MCP_REG_IOCON - 0xe00], 0x00000003);
    wr32(&s->spec[MCP_REG_DEVID - 0xe00], 0x00000014);
    layout(s);
    s->stuck_word = -1;
    s->resets++;
}

void sim_mcp_delay(void *user, uint32_t us) {
    sim_mcp_t *s = user;
    s->tbc += us;
}

// ------------------------------------------------------------------
// Bus side
// ------------------------------------------------------------------

static bool filter_match(sim_mcp_t *s, int m, const mcp_frame_t *f) {
    uint32_t obj = sfr32(s, MCP_REG_FLTOBJ(m));
    uint32_t msk = sfr32(s, MCP_REG_FLTMASK(m));
    if (msk & MCP_MASK_MIDE) {
        if (((obj & MCP_FLTOBJ_EXIDE) != 0) != f->ide) {
            return false;
        }
    }
    uint32_t sid = f->ide ? (f->id >> 18) & 0x7ff : f->id & 0x7ff;
    uint32_t eid = f->ide ? f->id & 0x3ffff : 0;
    uint32_t want_sid = MCP_FIELD_GET(MCP_FLTOBJ_SID_MASK, obj);
    uint32_t want_eid = MCP_FIELD_GET(MCP_FLTOBJ_EID_MASK, obj);
    uint32_t msid = MCP_FIELD_GET(MCP_MASK_MSID_MASK, msk);
    uint32_t meid = MCP_FIELD_GET(MCP_MASK_MEID_MASK, msk);
    if ((sid ^ want_sid) & msid) {
        return false;
    }
    if (f->ide && ((eid ^ want_eid) & meid)) {
        return false;
    }
    return true;
}

static uint32_t obj_id(const mcp_frame_t *f) {
    if (f->ide) {
        return MCP_FIELD_PREP(MCP_OBJ_ID_SID_MASK, (f->id >> 18) & 0x7ff) |
               MCP_FIELD_PREP(MCP_OBJ_ID_EID_MASK, f->id & 0x3ffff);
    }
    return f->id & 0x7ff;
}

static bool deliver(sim_mcp_t *s, const mcp_frame_t *f) {
    uint8_t mode = opmod(s);
    if (mode == MCP_MODE_CONFIG || mode == MCP_MODE_SLEEP) {
        return false;
    }
    if (f->fdf && mode == MCP_MODE_CAN2_0) {
        return false; // a classic controller sees an error, not a frame
    }
    for (int m = 0; m < 32; m++) {
        uint8_t fc = s->sfr[MCP_REG_FLTCON_BYTE(m)];
        if (!(fc & MCP_FLTCON_FLTEN) || !filter_match(s, m, f)) {
            continue;
        }
        int n = fc & MCP_FLTCON_FBP_MASK;
        sim_fifo_t *q = &s->fifo[n];
        uint32_t con = sfr32(s, MCP_REG_FIFOCON(n));
        if (n == 0 || (con & MCP_FIFOCON_TXEN) || q->depth == 0) {
            return false;
        }
        if (q->count == q->depth) {
            q->sticky |= MCP_FIFOSTA_RXOVIF;
            return false;
        }
        uint8_t *o = &s->ram[q->base + q->head * q->item];
        memset(o, 0, q->item);
        memset(&s->bad_word[(o - s->ram) / 4], 0, q->item / 4);
        uint32_t flags = MCP_FIELD_PREP(MCP_OBJ_FLAGS_DLC_MASK, f->dlc) |
                         MCP_FIELD_PREP(MCP_OBJ_FLAGS_FILHIT_MASK, m);
        flags |= f->ide ? MCP_OBJ_FLAGS_IDE : 0;
        flags |= f->rtr ? MCP_OBJ_FLAGS_RTR : 0;
        flags |= f->fdf ? MCP_OBJ_FLAGS_FDF : 0;
        flags |= f->brs ? MCP_OBJ_FLAGS_BRS : 0;
        flags |= f->esi ? MCP_OBJ_FLAGS_ESI : 0;
        wr32(&o[0], obj_id(f));
        wr32(&o[4], flags);
        int off = 8;
        if (con & MCP_FIFOCON_RXTSEN) {
            wr32(&o[8], ++s->tbc);
            off = 12;
        }
        uint8_t len = f->rtr ? 0 : mcp_dlc_to_len(f->dlc);
        if (!f->fdf && len > 8) {
            len = 8;
        }
        if (len > q->item - off) {
            len = (uint8_t)(q->item - off);
        }
        memcpy(&o[off], f->data, len);
        q->head = (uint8_t)((q->head + 1) % q->depth);
        q->count++;
        return true;
    }
    return false;
}

bool sim_mcp_receive(sim_mcp_t *s, const mcp_frame_t *f) {
    if (opmod(s) == MCP_MODE_INT_LOOPBACK) {
        return false; // internal loopback is disconnected from the bus
    }
    return deliver(s, f);
}

static void push_tef(sim_mcp_t *s, uint32_t id_word, uint32_t flags) {
    sim_fifo_t *t = &s->tef;
    if (t->depth == 0) {
        return;
    }
    if (t->count == t->depth) {
        t->sticky |= MCP_TEFSTA_TEFOVIF;
        return;
    }
    uint16_t off = (uint16_t)(t->base + t->head * t->item);
    uint8_t obj[8];
    wr32(&obj[0], id_word);
    wr32(&obj[4], flags);
    if (s->tef_stale_reads > 0) {
        // Flag the event now, write RAM later (errata).
        s->tef_pending = true;
        s->tef_pending_off = off;
        memcpy(s->tef_pending_obj, obj, 8);
        s->tef_pending_left = s->tef_stale_reads;
        s->tef_stale_reads = 0;
    } else {
        memcpy(&s->ram[off], obj, 8);
    }
    t->head = (uint8_t)((t->head + 1) % t->depth);
    t->count++;
}

// The chip reads a RAM word. Every error sets SECIF; a double one sets DEDIF
// too. Only the latest address is kept.
static bool ecc_check(sim_mcp_t *s, uint16_t off) {
    uint8_t bad = s->bad_word[off / 4];
    if (!bad || !(s->spec[MCP_REG_ECCCON - 0xe00] & MCP_ECCCON_ECCEN)) {
        return false;
    }
    wr32(&s->spec[MCP_REG_ECCSTAT - 0xe00],
         ((uint32_t)(MCP_RAM_START + (off & ~3u)) << 16) | MCP_ECCSTAT_SECIF |
             (bad == 2 ? MCP_ECCSTAT_DEDIF : 0));
    return true;
}

static bool can_transmit(uint8_t mode) {
    return mode == MCP_MODE_MIXED || mode == MCP_MODE_CAN2_0 ||
           mode == MCP_MODE_INT_LOOPBACK || mode == MCP_MODE_EXT_LOOPBACK;
}

static void transmit_fifo(sim_mcp_t *s, int n) {
    sim_fifo_t *q = &s->fifo[n];
    uint8_t mode = opmod(s);
    if (!q->txreq || !can_transmit(mode)) {
        return;
    }
    uint32_t con = sfr32(s, MCP_REG_CON);
    uint32_t fc = sfr32(s, MCP_REG_FIFOCON(n));
    bool loopback = mode == MCP_MODE_INT_LOOPBACK;
    while (q->count) {
        if (s->bus == SIM_BUS_NACK && !loopback) {
            bool limited = (con & MCP_CON_RTXAT) &&
                           MCP_FIELD_GET(MCP_FIFOCON_TXAT_MASK, fc) !=
                               MCP_FIFOCON_TXAT_UNLIMITED;
            if (limited) {
                q->sticky |= MCP_FIFOSTA_TXATIF | MCP_FIFOSTA_TXERR;
                q->txreq = false;
            }
            return; // unlimited: keeps retrying, stays pending
        }
        uint8_t *o = &s->ram[q->base + q->tail * q->item];
        uint32_t id_word = rd32(&o[0]);
        uint32_t flags = rd32(&o[4]);
        mcp_frame_t f;
        memset(&f, 0, sizeof(f));
        f.ide = (flags & MCP_OBJ_FLAGS_IDE) != 0;
        f.rtr = (flags & MCP_OBJ_FLAGS_RTR) != 0;
        f.fdf = (flags & MCP_OBJ_FLAGS_FDF) != 0;
        f.brs = (flags & MCP_OBJ_FLAGS_BRS) != 0;
        f.esi = (flags & MCP_OBJ_FLAGS_ESI) != 0;
        f.dlc = (uint8_t)MCP_FIELD_GET(MCP_OBJ_FLAGS_DLC_MASK, flags);
        uint32_t sid = MCP_FIELD_GET(MCP_OBJ_ID_SID_MASK, id_word);
        f.id = f.ide ? (sid << 18) | MCP_FIELD_GET(MCP_OBJ_ID_EID_MASK, id_word)
                     : sid;
        f.len = f.rtr ? 0 : mcp_dlc_to_len(f.dlc);
        if (!f.fdf && f.len > 8) {
            f.len = 8;
        }
        memcpy(f.data, &o[8], f.len);
        bool bad = false, bad2 = false;
        for (uint16_t i = 0; i < 8 + f.len; i += 4) {
            uint16_t off = (uint16_t)(o - s->ram + i);
            if (ecc_check(s, off)) {
                bad = true;
                bad2 |= s->bad_word[off / 4] == 2;
            }
        }
        if (bad) {
            sfr_set32(s, MCP_REG_INT, sfr32(s, MCP_REG_INT) | MCP_INT_SERRIF);
        }
        if (bad2 && !loopback) {
            // Seen on a bus: the frame stays queued and the mode changes. In
            // internal loopback it is sent all the same. That a single-bit
            // error does not stop it either is the worst case, not measured.
            set_opmod(s, MCP_MODE_RESTRICTED);
            return;
        }
        if (s->nsent < SIM_MAX_SENT) {
            s->sent[s->nsent++] = f;
        }
        if (con & MCP_CON_STEF) {
            push_tef(s, id_word, flags);
        }
        if (loopback) {
            deliver(s, &f);
        }
        q->tail = (uint8_t)((q->tail + 1) % q->depth);
        q->count--;
    }
    q->txreq = false;
}

void sim_mcp_step(sim_mcp_t *s) {
    for (int n = 1; n < 32; n++) {
        transmit_fifo(s, n);
    }
}

// ------------------------------------------------------------------
// Register side effects
// ------------------------------------------------------------------

static int fifo_of_con_byte1(uint16_t a) {
    if (a < 0x050 || a >= 0x050 + 0xc * 32) {
        return -1;
    }
    return ((a - 0x050) % 0xc == 1) ? (a - 0x050) / 0xc : -1;
}

static int fifo_of_sta_byte0(uint16_t a) {
    if (a < 0x054 || a >= 0x054 + 0xc * 32) {
        return -1;
    }
    return ((a - 0x054) % 0xc == 0) ? (a - 0x054) / 0xc : -1;
}

static void refresh(sim_mcp_t *s) {
    // FRESET stays set for as long as the chip is in configuration mode, and
    // reads 0 otherwise (seen on an MCP2518FD).
    uint8_t freset =
        opmod(s) == MCP_MODE_CONFIG ? (uint8_t)(MCP_FIFOCON_FRESET >> 8) : 0;
    uint32_t intr = sfr32(s, MCP_REG_INT);
    intr &= ~(MCP_INT_RXIF | MCP_INT_TXIF | MCP_INT_TEFIF | MCP_INT_TXATIF |
              MCP_INT_RXOVIF | MCP_INT_ECCIF);
    for (int n = 0; n < 32; n++) {
        sim_fifo_t *q = &s->fifo[n];
        uint32_t fc = sfr32(s, MCP_REG_FIFOCON(n));
        bool tx = n == 0 || (fc & MCP_FIFOCON_TXEN);
        uint32_t sta = q->sticky;
        if (q->depth) {
            if (tx ? q->count < q->depth : q->count > 0) {
                sta |= MCP_FIFOSTA_TFNRFNIF;
            }
            if (!tx && (q->count >= q->depth / 2 ||
                        (s->false_half_full && q->count))) {
                sta |= MCP_FIFOSTA_TFHRFHIF;
            }
            sta |=
                MCP_FIELD_PREP(MCP_FIFOSTA_FIFOCI_MASK, tx ? q->tail : q->head);
            uint16_t idx = tx ? q->head : q->tail;
            sfr_set32(s, MCP_REG_FIFOUA(n),
                      (uint32_t)(q->base + idx * q->item));
        }
        sfr_set32(s, MCP_REG_FIFOSTA(n), sta);
        // FIFOCON byte 1: UINC reads 0, TXREQ reads pending
        s->sfr[MCP_REG_FIFOCON(n) + 1] =
            freset | (q->txreq ? (uint8_t)(MCP_FIFOCON_TXREQ >> 8) : 0);
        if (!tx && q->count && (fc & MCP_FIFOCON_TFNRFNIE)) {
            intr |= MCP_INT_RXIF;
        }
        if ((q->sticky & MCP_FIFOSTA_TXATIF) && (fc & MCP_FIFOCON_TXATIE)) {
            intr |= MCP_INT_TXATIF;
        }
        if ((q->sticky & MCP_FIFOSTA_RXOVIF) && (fc & MCP_FIFOCON_RXOVIE)) {
            intr |= MCP_INT_RXOVIF;
        }
    }
    uint32_t tefsta = s->tef.sticky;
    if (s->tef.count) {
        tefsta |= MCP_TEFSTA_TEFNEIF;
        if (sfr32(s, MCP_REG_TEFCON) & MCP_TEFCON_TEFNEIE) {
            intr |= MCP_INT_TEFIF;
        }
    }
    sfr_set32(s, MCP_REG_TEFSTA, tefsta);
    sfr_set32(s, MCP_REG_TEFUA,
              (uint32_t)(s->tef.base + s->tef.tail * s->tef.item));
    s->sfr[MCP_REG_TEFCON + 1] = freset;
    uint32_t ecc = rd32(&s->spec[MCP_REG_ECCSTAT - 0xe00]);
    if (ecc & (MCP_ECCSTAT_SECIF | MCP_ECCSTAT_DEDIF)) {
        intr |= MCP_INT_ECCIF;
    }
    sfr_set32(s, MCP_REG_INT, intr);
}

static uint8_t *cell(sim_mcp_t *s, uint16_t a) {
    if (a < sizeof(s->sfr)) {
        return &s->sfr[a];
    }
    if (a >= MCP_RAM_START && a < MCP_RAM_START + MCP_RAM_SIZE) {
        return &s->ram[a - MCP_RAM_START];
    }
    if (a >= 0xe00 && a < 0xe00 + sizeof(s->spec)) {
        return &s->spec[a - 0xe00];
    }
    return NULL;
}

static uint8_t read_byte(sim_mcp_t *s, uint16_t a) {
    if (s->tef_pending && a >= MCP_RAM_START + s->tef_pending_off &&
        a < MCP_RAM_START + s->tef_pending_off + 8) {
        // Count one read per object (at its first byte).
        if (a == MCP_RAM_START + s->tef_pending_off) {
            if (s->tef_pending_left > 0) {
                s->tef_pending_left--;
            } else {
                memcpy(&s->ram[s->tef_pending_off], s->tef_pending_obj, 8);
                s->tef_pending = false;
            }
        }
    }
    if (a >= MCP_RAM_START && a < MCP_RAM_START + MCP_RAM_SIZE && a % 4 == 0) {
        ecc_check(s, (uint16_t)(a - MCP_RAM_START));
    }
    uint8_t *c = cell(s, a);
    return c ? *c : 0;
}

static void write_byte(sim_mcp_t *s, uint16_t a, uint8_t v) {
    int n;
    uint8_t mode = opmod(s);
    if (a == MCP_REG_CON_B3) {
        uint8_t req = v & 0x07;
        s->mode_requests++;
        s->sfr[a] = req; // ABAT self-clears
        if (v & (MCP_CON_ABAT >> 24)) {
            for (n = 0; n < 32; n++) {
                if (s->fifo[n].txreq) {
                    s->fifo[n].txreq = false;
                    s->fifo[n].sticky |= MCP_FIFOSTA_TXABT;
                }
            }
        }
        if (req == MCP_MODE_CONFIG) {
            sfr_set32(s, MCP_REG_TREC, 0);
        } else if (mode == MCP_MODE_CONFIG) {
            layout(s);
        }
        set_opmod(s, req);
        return;
    }
    if (a == MCP_REG_CON_B2) {
        // OPMOD (bits 7:5) is read only
        if (mode == MCP_MODE_CONFIG) {
            s->sfr[a] = (uint8_t)((s->sfr[a] & 0xe0) | (v & 0x1f));
        }
        return;
    }
    if (a == MCP_REG_CON || a == MCP_REG_CON + 1) {
        if (mode == MCP_MODE_CONFIG) {
            s->sfr[a] = v;
        }
        return;
    }
    if (a == MCP_REG_INT || a == MCP_REG_INT + 1) {
        uint8_t clearable =
            (uint8_t)(MCP_INT_IF_CLEARABLE >> ((a - MCP_REG_INT) * 8));
        s->sfr[a] =
            (uint8_t)((s->sfr[a] & ~clearable) | (s->sfr[a] & v & clearable));
        return;
    }
    if ((n = fifo_of_con_byte1(a)) >= 0) {
        sim_fifo_t *q = &s->fifo[n];
        bool tx = n == 0 || (sfr32(s, MCP_REG_FIFOCON(n)) & MCP_FIFOCON_TXEN);
        if (v & (MCP_FIFOCON_FRESET >> 8)) {
            fifo_clear(q);
            return;
        }
        if ((v & (MCP_FIFOCON_UINC >> 8)) && q->depth) {
            if (tx && q->count < q->depth) {
                q->head = (uint8_t)((q->head + 1) % q->depth);
                q->count++;
            } else if (!tx && q->count) {
                q->tail = (uint8_t)((q->tail + 1) % q->depth);
                q->count--;
            }
        }
        if (tx && (v & (MCP_FIFOCON_TXREQ >> 8))) {
            q->txreq = true;
            if (!s->hold_tx) {
                transmit_fifo(s, n);
            }
        }
        return;
    }
    if ((n = fifo_of_sta_byte0(a)) >= 0) {
        uint8_t w1c = MCP_FIFOSTA_RXOVIF | MCP_FIFOSTA_TXATIF |
                      MCP_FIFOSTA_TXERR | MCP_FIFOSTA_TXLARB |
                      MCP_FIFOSTA_TXABT;
        s->fifo[n].sticky &= (uint8_t)(v | ~w1c);
        return;
    }
    if (a == MCP_REG_TEFCON + 1) {
        if (v & (MCP_TEFCON_FRESET >> 8)) {
            fifo_clear(&s->tef);
        } else if ((v & (MCP_TEFCON_UINC >> 8)) && s->tef.count) {
            s->tef.tail = (uint8_t)((s->tef.tail + 1) % s->tef.depth);
            s->tef.count--;
        }
        return;
    }
    if (a == MCP_REG_TEFSTA) {
        s->tef.sticky &= (uint8_t)(v | ~MCP_TEFSTA_TEFOVIF);
        return;
    }
    if (a >= MCP_REG_ECCSTAT && a < MCP_REG_ECCSTAT + 4) {
        s->spec[a - 0xe00] &= v; // flags clear on 0
        return;
    }
    if (a == MCP_REG_CRC_B2) {
        s->spec[a - 0xe00] &= v;
        return;
    }
    if (a >= MCP_REG_FIFOSTA(0) && a < 0x1d0 && fifo_of_con_byte1(a) < 0) {
        // FIFOSTA/FIFOUA other bytes and FIFOCON bytes 0, 2, 3
        uint16_t rel = (uint16_t)((a - 0x050) % 0xc);
        if (rel >= 4) {
            return; // status and user address are read only
        }
    }
    if (a == MCP_REG_TEFSTA + 1 ||
        (a >= MCP_REG_TEFUA && a < MCP_REG_TEFUA + 4)) {
        return;
    }
    uint8_t *c = cell(s, a);
    if (c) {
        *c = v;
    }
    if (a >= MCP_RAM_START && a < MCP_RAM_START + MCP_RAM_SIZE &&
        (a - MCP_RAM_START) / 4 != s->stuck_word) {
        s->bad_word[(a - MCP_RAM_START) / 4] = 0;
    }
}

static void raise_crc_flag(sim_mcp_t *s, uint32_t flag) {
    uint32_t crc = rd32(&s->spec[MCP_REG_CRC - 0xe00]);
    wr32(&s->spec[MCP_REG_CRC - 0xe00], crc | flag);
}

// ------------------------------------------------------------------
// SPI
// ------------------------------------------------------------------

static bool in_ram(uint16_t a) {
    return a >= MCP_RAM_START && a < MCP_RAM_START + MCP_RAM_SIZE;
}

int sim_mcp_xfer(void *user, const uint8_t *tx, uint8_t *rx, size_t len) {
    sim_mcp_t *s = user;
    s->xfers++;
    memset(rx, 0, len);
    if (s->dead) {
        memset(rx, 0xff, len);
        return 0;
    }
    if (len < 2) {
        return 0;
    }
    uint16_t cmd = (uint16_t)((tx[0] << 8) | tx[1]);
    uint16_t instr = cmd & 0xf000;
    uint16_t addr = cmd & MCP_SPI_ADDR_MASK;

    switch (instr) {
    case MCP_SPI_RESET:
        if (len == 2 && addr == 0 && opmod(s) == MCP_MODE_CONFIG) {
            int resets = s->resets;
            sim_bus_t bus = s->bus;
            sim_mcp_init(s);
            s->resets = resets + 1;
            s->bus = bus;
        }
        return 0;
    case MCP_SPI_READ: {
        refresh(s);
        for (size_t i = 2; i < len; i++) {
            rx[i] = read_byte(s, (uint16_t)(addr + i - 2));
        }
        return 0;
    }
    case MCP_SPI_READ_CRC: {
        if (len < 5) {
            return 0;
        }
        refresh(s);
        size_t n = in_ram(addr) ? (size_t)tx[2] * 4 : tx[2];
        uint8_t data[1020];
        for (size_t i = 0; i < n && i < sizeof(data); i++) {
            data[i] = read_byte(s, (uint16_t)(addr + i));
        }
        uint16_t crc = mcp_crc16(MCP_CRC_SEED, tx, 3);
        crc = mcp_crc16(crc, data, n);
        // The chip clocks out n bytes and its CRC whatever the host expects.
        uint8_t out[1022];
        memcpy(out, data, n);
        out[n] = (uint8_t)(crc >> 8);
        out[n + 1] = (uint8_t)crc;
        if (s->corrupt_reads > 0) {
            s->corrupt_reads--;
            out[0] ^= 0x04;
        }
        for (size_t i = 3; i < len && i - 3 < n + 2; i++) {
            rx[i] = out[i - 3];
        }
        return 0;
    }
    case MCP_SPI_WRITE:
        for (size_t i = 2; i < len; i++) {
            write_byte(s, (uint16_t)(addr + i - 2), tx[i]);
        }
        return 0;
    case MCP_SPI_WRITE_CRC: {
        size_t n = in_ram(addr) ? (size_t)tx[2] * 4 : tx[2];
        if (len != 3 + n + 2) {
            raise_crc_flag(s, MCP_CRC_FERRIF);
            return 0;
        }
        uint8_t data[1020];
        memcpy(data, &tx[3], n);
        bool damaged = false;
        if (s->corrupt_writes > 0) {
            s->corrupt_writes--;
            data[0] ^= 0x10;
            damaged = true;
        }
        uint16_t crc = mcp_crc16(MCP_CRC_SEED, tx, 3);
        crc = mcp_crc16(crc, data, n);
        uint16_t sent = (uint16_t)((tx[3 + n] << 8) | tx[4 + n]);
        if (crc != sent) {
            raise_crc_flag(s, MCP_CRC_CRCERRIF);
            if (damaged) {
                s->crc_writes_damaged++;
            }
        }
        // WRITE_CRC executes even when the CRC is wrong.
        for (size_t i = 0; i < n; i++) {
            write_byte(s, (uint16_t)(addr + i), data[i]);
        }
        return 0;
    }
    case MCP_SPI_WRITE_SAFE: {
        if (len != 5) {
            raise_crc_flag(s, MCP_CRC_FERRIF);
            return 0;
        }
        uint8_t v = tx[2];
        if (s->corrupt_writes > 0) {
            s->corrupt_writes--;
            v ^= 0x10;
        } else if (s->corrupt_safe_writes > 0) {
            s->corrupt_safe_writes--;
            v ^= 0x10;
        }
        uint8_t check[3] = {tx[0], tx[1], v};
        uint16_t crc = mcp_crc16(MCP_CRC_SEED, check, 3);
        uint16_t sent = (uint16_t)((tx[3] << 8) | tx[4]);
        if (crc != sent) {
            raise_crc_flag(s, MCP_CRC_CRCERRIF);
            s->safe_writes_refused++;
            return 0; // refused
        }
        write_byte(s, addr, v);
        return 0;
    }
    default:
        return 0;
    }
}

// ------------------------------------------------------------------
// Test hooks
// ------------------------------------------------------------------

void sim_mcp_set_trec(sim_mcp_t *s, uint32_t trec) {
    sfr_set32(s, MCP_REG_TREC, trec);
    sfr_set32(s, MCP_REG_INT, sfr32(s, MCP_REG_INT) | MCP_INT_CERRIF);
}

void sim_mcp_inject_serr(sim_mcp_t *s) {
    sfr_set32(s, MCP_REG_INT, sfr32(s, MCP_REG_INT) | MCP_INT_SERRIF);
    set_opmod(s, MCP_MODE_RESTRICTED);
}

void sim_mcp_damage_ram(sim_mcp_t *s, uint16_t off, bool double_bit) {
    s->bad_word[off / 4] = double_bit ? 2 : 1;
    s->ram[off] ^= double_bit ? 0x18 : 0x08;
}

void sim_mcp_inject_bus_error(sim_mcp_t *s, uint32_t bdiag1) {
    sfr_set32(s, MCP_REG_BDIAG1, bdiag1);
    sfr_set32(s, MCP_REG_INT, sfr32(s, MCP_REG_INT) | MCP_INT_IVMIF);
}

bool sim_mcp_int_asserted(sim_mcp_t *s) {
    refresh(s);
    uint32_t intr = sfr32(s, MCP_REG_INT);
    return (intr & 0xffff & (intr >> 16)) != 0;
}

uint8_t sim_mcp_opmod(sim_mcp_t *s) { return opmod(s); }

uint32_t sim_mcp_reg(sim_mcp_t *s, uint16_t a) {
    refresh(s);
    uint8_t b[4];
    for (int i = 0; i < 4; i++) {
        uint8_t *c = cell(s, (uint16_t)(a + i));
        b[i] = c ? *c : 0;
    }
    return rd32(b);
}
