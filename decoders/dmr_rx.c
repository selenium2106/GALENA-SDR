/* dmr_rx.c — DMR call-information decoder. See dmr_rx.h for the chain and the references. GPLv3. */
#include "dmr_rx.h"
#include "dmr_tables.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>
#ifdef DMR_TRACE
#include <stdio.h>
#endif

#define NPH        10                 /* sampling phases per symbol (48 kHz / 4800 Bd) */
#define RING       256                /* dibits kept per phase */
#define CH_TAPS    33
#define PO_TAPS    25
#define SYNC_TOL   5
#define MASK48     0xFFFFFFFFFFFFull
#define ALPHA      (1.0f / 128.0f)

/* 48-bit sync words, first bit sent = most significant */
static const uint64_t SYNC_W[4] = { 0x755FD7DF75F7ull,   /* BS voice */
                                    0xDFF57D75DF5Dull,   /* BS data  */
                                    0x7F7D5DD57DFDull,   /* MS voice */
                                    0xD5D7F77FD757ull }; /* MS data  */
enum { S_BSV = 0, S_BSD, S_MSV, S_MSD };

typedef struct {
    float    mu, am;
    uint64_t sh;
    uint32_t cnt;
    uint8_t  ring[RING];
} ph_t;

typedef struct { uint8_t active, p, pol, type, d; uint32_t last_n, best_n, best_cnt; } cand_t;

enum { PK_SYNC = 1, PK_VOICE };
/* PK_VOICE: the next burst of a voice call on one slot (k = 0 frame A with a sync, 1..5 = B..F with an EMB), 288 dibits after the last */
typedef struct { uint8_t used, kind, p, pol, type, k, slot, miss, conf; uint32_t S, need, n; } pend_t;

typedef struct { uint8_t valid; uint8_t flco; uint32_t src, dst, last_ms; } call_t;
typedef struct { uint8_t ok[4]; uint32_t frag[4]; uint8_t slot; } emb_t;

struct dmr_rx {
    dmr_cb_t cb; void *user;
    float ch_i[CH_TAPS], ch_q[CH_TAPS], ch_h[CH_TAPS]; int ch_pos;
    float po_d[PO_TAPS], po_h[PO_TAPS]; int po_pos;
    float pi, pq, yprev; int have_prev;
    /* AFC: a complex mixer in front of the channel filter. The dial can be several kHz off the repeater (the filter only passes about
     * +-2 kHz): while locked it follows the mean of the FM discriminator, and with no sync for a while it searches around the last good value. */
    float nco_c, nco_s, nco_dc, nco_ds;       /* rotator state and per-sample step */
    float afc_hz, afc_good_hz;                /* current correction / last one that gave sync */
    double afc_sum; uint32_t afc_n, afc_ok0, afc_idle; int afc_k, afc_once;   /* afc_once: it has locked since the last retune */
    uint32_t t3;                      /* time of the next 48 kHz output, in thirds of an input sample */
    uint32_t m;                       /* input sample index */
    uint32_t n48;
    ph_t ph[NPH];
    cand_t cand;
    pend_t pend[8];
    int cc;                           /* colour code, -1 unknown */
    uint32_t tc_n; int tc_ref, tc_conf;        /* tick of the last exact TACT and its TC bit (-1 none): the slot alternates every 144 dibits */
    uint32_t last_sync_ms; int have_sync;
    int inv;
    call_t call[2];
    emb_t emb[2];
    dmr_voice_cb_t vcb; void *vuser;
    uint8_t held[2][3][4][24]; uint8_t held_ok[2];   /* frames of burst A waiting for the confirmation */
    uint32_t last_n[2];               /* tick of the last voice burst handed over per slot: several sync candidates / chains must not repeat it */
    uint32_t chain_n[2];              /* tick of the next expected burst of the voice chain on slot 1 / 2, 0 = no chain */
    dmr_stats_t st;
};

size_t dmr_rx_state_size(void) { return sizeof(struct dmr_rx); }

/* ---------------------------------------------------------------- FEC helpers */
static int pc32(uint32_t x) { return __builtin_popcount(x); }

static uint8_t ham15_par(const uint8_t *d)
{
    uint8_t c0 = d[0] ^ d[1] ^ d[2] ^ d[3] ^ d[5] ^ d[7] ^ d[8];
    uint8_t c1 = d[1] ^ d[2] ^ d[3] ^ d[4] ^ d[6] ^ d[8] ^ d[9];
    uint8_t c2 = d[2] ^ d[3] ^ d[4] ^ d[5] ^ d[7] ^ d[9] ^ d[10];
    uint8_t c3 = d[0] ^ d[1] ^ d[2] ^ d[4] ^ d[6] ^ d[7] ^ d[10];
    return (uint8_t)(c0 << 3 | c1 << 2 | c2 << 1 | c3);
}
static uint8_t ham13_par(const uint8_t *d)
{
    uint8_t c0 = d[0] ^ d[1] ^ d[3] ^ d[5] ^ d[6];
    uint8_t c1 = d[0] ^ d[1] ^ d[2] ^ d[4] ^ d[6] ^ d[7];
    uint8_t c2 = d[0] ^ d[1] ^ d[2] ^ d[3] ^ d[5] ^ d[7] ^ d[8];
    uint8_t c3 = d[0] ^ d[2] ^ d[4] ^ d[5] ^ d[8];
    return (uint8_t)(c0 << 3 | c1 << 2 | c2 << 1 | c3);
}
static uint8_t ham16_par(const uint8_t *d)
{
    uint8_t c0 = d[0] ^ d[1] ^ d[2] ^ d[3] ^ d[5] ^ d[7] ^ d[8];
    uint8_t c1 = d[1] ^ d[2] ^ d[3] ^ d[4] ^ d[6] ^ d[8] ^ d[9];
    uint8_t c2 = d[2] ^ d[3] ^ d[4] ^ d[5] ^ d[7] ^ d[9] ^ d[10];
    uint8_t c3 = d[0] ^ d[1] ^ d[2] ^ d[4] ^ d[6] ^ d[7] ^ d[10];
    uint8_t c4 = d[0] ^ d[2] ^ d[5] ^ d[6] ^ d[8] ^ d[9] ^ d[10];
    return (uint8_t)(c0 << 4 | c1 << 3 | c2 << 2 | c3 << 1 | c4);
}

/* w[0..n-1]: data then parity. kind 15: Hamming(15,11); 13: (13,9); 16: (16,11,4).
 * Returns 0 = valid, 1 = one bit corrected, -1 = cannot be corrected. */
static int ham_fix(uint8_t *w, int kind)
{
    int nd = kind == 13 ? 9 : 11, np = kind == 16 ? 5 : 4, n = nd + np;
    uint8_t (*par)(const uint8_t *) = kind == 15 ? ham15_par : kind == 13 ? ham13_par : ham16_par;
    uint8_t rx = 0; for (int i = 0; i < np; ++i) rx = (uint8_t)(rx << 1 | w[nd + i]);
    if (par(w) == rx) return 0;
    for (int j = 0; j < n; ++j) {
        w[j] ^= 1;
        rx = 0; for (int i = 0; i < np; ++i) rx = (uint8_t)(rx << 1 | w[nd + i]);
        if (par(w) == rx) return 1;
        w[j] ^= 1;
    }
    return -1;
}

/* BPTC(196,96): 196 received bits (98 + 98 of the burst) -> 12 bytes (the 9-byte LC / CSBK payload + 3 check bytes) */
int dmr_bptc19696_decode(const uint8_t in[196], uint8_t out[12])
{
    uint8_t m[13][15];
    for (int i = 0; i < 196; ++i) {
        int v = in[(i * 181) % 196] & 1;
        if (i >= 1) m[(i - 1) / 15][(i - 1) % 15] = (uint8_t)v;
    }
    int fixes = 0, ok = 0;
    for (int it = 0; it < 5 && !ok; ++it) {
        int bad = 0;
        for (int r = 0; r < 13; ++r) { int f = ham_fix(m[r], 15); if (f < 0) bad++; else fixes += f; }
        for (int c = 0; c < 15; ++c) {
            uint8_t w[13]; for (int r = 0; r < 13; ++r) w[r] = m[r][c];
            int f = ham_fix(w, 13);
            if (f < 0) bad++; else if (f > 0) { fixes++; for (int r = 0; r < 13; ++r) m[r][c] = w[r]; }
        }
        ok = !bad;
        if (ok) {                                   /* a column fix can break a row: check the rows once more */
            for (int r = 0; r < 13; ++r) { uint8_t w[15]; memcpy(w, m[r], 15); if (ham_fix(w, 15) != 0) ok = 0; }
        }
    }
    if (!ok) return -1;
    memset(out, 0, 12);
    int k = 0;
    for (int r = 0; r < 9; ++r)
        for (int c = (r == 0 ? 3 : 0); c < 11; ++c, ++k)
            out[k >> 3] |= (uint8_t)(m[r][c] << (7 - (k & 7)));
    return fixes;
}

static uint8_t gmul(uint8_t a, uint8_t b)
{
    uint8_t p = 0;
    while (b) { if (b & 1) p ^= a; a = (uint8_t)((a << 1) ^ ((a & 0x80) ? 0x1D : 0)); b >>= 1; }
    return p;
}
/* RS(12,9) over GF(256) (x^8+x^4+x^3+x^2+1), g(x) = x^3 + 14 x^2 + 56 x + 64. Check bytes of a header LC are XORed
 * with 0x96, those of a terminator LC with 0x99 (CSBK use CRC instead). */
int dmr_rs129_check(const uint8_t lc[12], uint8_t mask)
{
    uint8_t p[3] = { 0, 0, 0 };
    for (int i = 0; i < 9; ++i) {
        uint8_t d = lc[i] ^ p[2];
        p[2] = p[1] ^ gmul(14, d);
        p[1] = p[0] ^ gmul(56, d);
        p[0] = gmul(64, d);
    }
    return lc[9] == (uint8_t)(p[2] ^ mask) && lc[10] == (uint8_t)(p[1] ^ mask) && lc[11] == (uint8_t)(p[0] ^ mask);
}

/* RS(12,9) has 3 check bytes: one wrong byte can be corrected. 0 = valid, 1 = one byte repaired in lc[], -1 = no (or more than one error). */
int dmr_rs129_fix(uint8_t lc[12], uint8_t mask)
{
    uint8_t p[3] = { 0, 0, 0 };
    for (int i = 0; i < 9; ++i) {
        uint8_t d = lc[i] ^ p[2];
        p[2] = p[1] ^ gmul(14, d);
        p[1] = p[0] ^ gmul(56, d);
        p[0] = gmul(64, d);
    }
    const uint8_t s[3] = { (uint8_t)(p[2] ^ mask ^ lc[9]), (uint8_t)(p[1] ^ mask ^ lc[10]), (uint8_t)(p[0] ^ mask ^ lc[11]) };
    if (!s[0] && !s[1] && !s[2]) return 0;
    /* an error in a check byte shows up directly in the syndrome */
    if (s[0] && !s[1] && !s[2]) { lc[9] ^= s[0]; return 1; }
    if (!s[0] && s[1] && !s[2]) { lc[10] ^= s[1]; return 1; }
    if (!s[0] && !s[1] && s[2]) { lc[11] ^= s[2]; return 1; }
    /* an error e in data byte i gives s = e * (check bytes of a lone byte i): try each position */
    for (int i = 0; i < 9; ++i) {
        uint8_t q[3] = { 0, 0, 0 };
        for (int j = 0; j < 9; ++j) {
            uint8_t d = (uint8_t)((j == i ? 1 : 0) ^ q[2]);
            q[2] = q[1] ^ gmul(14, d);
            q[1] = q[0] ^ gmul(56, d);
            q[0] = gmul(64, d);
        }
        if (!q[0]) continue;
        for (int e = 1; e < 256; ++e)
            if (gmul((uint8_t)e, q[2]) == s[0] && gmul((uint8_t)e, q[1]) == s[1] && gmul((uint8_t)e, q[0]) == s[2]) { lc[i] ^= (uint8_t)e; return 1; }
    }
    return -1;
}

uint16_t dmr_crc_ccitt(const uint8_t *d, size_t n)
{
    uint16_t c = 0;
    for (size_t i = 0; i < n; ++i) {
        c ^= (uint16_t)(d[i] << 8);
        for (int b = 0; b < 8; ++b) c = (uint16_t)((c & 0x8000) ? (c << 1) ^ 0x1021 : c << 1);
    }
    return (uint16_t)~c;
}

const uint32_t *dmr_test_golay(void) { return dmr_golay_20_8; }     /* for the tests */

int dmr_golay_2087_decode(uint32_t w20, int *data)
{
    int best = 99, bd = 0;
    for (int d = 0; d < 256; ++d) {
        int e = pc32((w20 ^ dmr_golay_20_8[d]) & 0xFFFFF);
        if (e < best) { best = e; bd = d; }
    }
    if (best > 2) return -1;
    *data = bd;
    return best;
}

static int qr_decode(uint32_t w16, int *data)
{
    int best = 99, bd = 0;
    for (int d = 0; d < 128; ++d) {
        int e = pc32((w16 ^ dmr_qr_16_7[d]) & 0xFFFF);
        if (e < best) { best = e; bd = d; }
    }
    if (best > 1) return -1;
    *data = bd;
    return best;
}

/* ---------------------------------------------------------------- events */
static uint32_t now_ms(const dmr_rx_t *rx) { return (uint32_t)(((uint64_t)rx->st.samples * 1000u) / 32000u); }

static void evt_init(dmr_rx_t *rx, dmr_evt_t *e, int kind, int bs, int slot)
{
    memset(e, 0, sizeof *e);
    e->kind = (uint8_t)kind; e->bs = (uint8_t)bs; e->slot = (uint8_t)slot;
    e->cc = rx->cc >= 0 ? (uint8_t)rx->cc : 255; e->data_type = 255; e->crc_ok = 1;
}

static void lc_fields(dmr_evt_t *e, const uint8_t *lc)
{
    e->flco = lc[0] & 0x3F; e->fid = lc[1];
    e->emergency = (lc[2] >> 7) & 1; e->encrypted = (lc[2] >> 6) & 1;
    e->dst = (uint32_t)lc[3] << 16 | (uint32_t)lc[4] << 8 | lc[5];
    e->src = (uint32_t)lc[6] << 16 | (uint32_t)lc[7] << 8 | lc[8];
    e->group = e->flco == 0;
}

static void emit_call(dmr_rx_t *rx, dmr_evt_t *e)
{
    call_t *c = &rx->call[e->slot == 2 ? 1 : 0];
    uint32_t t = now_ms(rx);
    if (c->valid && c->src == e->src && c->dst == e->dst && c->flco == e->flco && t - c->last_ms < 4000u) { c->last_ms = t; return; }
    c->valid = 1; c->src = e->src; c->dst = e->dst; c->flco = e->flco; c->last_ms = t;
    rx->st.calls++;
    if (rx->cb) rx->cb(e, rx->user);
}

static void note_sync(dmr_rx_t *rx, int bs, int slot, int pol)
{
    uint32_t t = now_ms(rx);
    rx->inv = pol;
    if (!rx->have_sync || t - rx->last_sync_ms > 5000u) {
        dmr_evt_t e; evt_init(rx, &e, DMR_EVT_SYNC, bs, slot);
        if (rx->cb) rx->cb(&e, rx->user);
    }
    rx->have_sync = 1; rx->last_sync_ms = t;
}

/* ---------------------------------------------------------------- burst decoding */
static uint8_t dib(const dmr_rx_t *rx, int p, uint32_t idx, int pol)
{
    return (uint8_t)((rx->ph[p].ring[idx & (RING - 1)] ^ (pol ? 2 : 0)) & 3);
}

/* time slot of a base-station frame from its CACH. TACT = AT, TC, LCSS1, LCSS0 + three Hamming(7,4) parity bits, sent at
 * CACH bit positions 0, 4, 8, 12, 14, 18, 22 (checked on a real repeater: the words that occur satisfy
 * p0 = AT^TC^LCSS1, p1 = TC^LCSS1^LCSS0, p2 = AT^TC^LCSS0). TC = 0: slot 1, TC = 1: slot 2. 0 = TACT not decodable. */
static int cach_slot(dmr_rx_t *rx, const uint8_t *cach, uint32_t n)
{
    static const uint8_t pos[7] = { 0, 4, 8, 12, 14, 18, 22 };
    unsigned w = 0;
    for (int i = 0; i < 7; ++i) w = w << 1 | cach[pos[i]];
    int tc = -1, dist = 9;
    for (unsigned d = 0; d < 16; ++d) {
        unsigned at = d >> 3 & 1, t = d >> 2 & 1, l1 = d >> 1 & 1, l0 = d & 1;
        unsigned cw = d << 3 | (at ^ t ^ l1) << 2 | (t ^ l1 ^ l0) << 1 | (at ^ t ^ l0);
        int e = pc32(w ^ cw);
        if (e < dist) { dist = e; tc = (int)t; }
    }
    int pred = -1;
    if (rx->tc_ref >= 0) {                       /* the slot alternates every 144 dibits (1440 ticks of 48 kHz) */
        int32_t dn = (int32_t)(n - rx->tc_n);
        int32_t fr = (dn + 720) / 1440;
        if (dn >= 0 && dn < 1440 * 400 && abs(dn - fr * 1440) < 80) pred = (rx->tc_ref ^ (fr & 1)) & 1;
    }
    if (dist == 0) {
        /* a garbled CACH is a valid TACT word 1 time in 8: a different TC than predicted must be seen 3 times in a row */
        if (pred < 0 || pred == tc) { rx->tc_ref = tc; rx->tc_n = n; rx->tc_conf = 0; return tc + 1; }
        if (++rx->tc_conf >= 3) { rx->tc_ref = tc; rx->tc_n = n; rx->tc_conf = 0; return tc + 1; }
        return pred + 1;
    }
    if (pred >= 0) return pred + 1;
    return dist <= 1 ? tc + 1 : 0;
}

/* returns 1 if the burst is a data burst (slot type decoded) */
static int decode_data_burst(dmr_rx_t *rx, const pend_t *it, int pol, const uint8_t *bits, const uint8_t *cach, int bs)
{
    uint32_t w = 0;
    for (int i = 0; i < 10; ++i) w = w << 1 | bits[98 + i];
    for (int i = 0; i < 10; ++i) w = w << 1 | bits[156 + i];
    int data;
    int err = dmr_golay_2087_decode(w, &data);
    int cc = data >> 4, dt = data & 15;
    if (err < 0 || dt > 11 || (rx->cc >= 0 && cc != rx->cc && err > 0)) { rx->st.bursts_bad++; return 0; }
    rx->st.bursts_ok++;
    rx->cc = cc;
    rx->st.dt[dt]++;
    int slot = bs ? cach_slot(rx, cach, it->n) : 0;
#ifdef DMR_TRACE
    if (bs) { fprintf(stderr, "CACH "); for (int i = 0; i < 24; ++i) fprintf(stderr, "%d", cach[i]); fprintf(stderr, " S %u dt %d cc %d\n", (unsigned)it->S, dt, cc); }
#endif
    note_sync(rx, bs, slot, pol);

    uint8_t info[196], lc[12];
    memcpy(info, bits, 98); memcpy(info + 98, bits + 166, 98);
    dmr_evt_t e;
    switch (dt) {
    case 1: case 2:
        if (dmr_bptc19696_decode(info, lc) < 0) { rx->st.lc_bad++; break; }
        { const int rf = dmr_rs129_fix(lc, dt == 1 ? 0x96 : 0x99);
          if (rf < 0) { rx->st.lc_bad++; break; }
          if (rf > 0) rx->st.lc_rs_fixed++; }
        rx->st.lc_ok++;
        evt_init(rx, &e, dt == 1 ? DMR_EVT_VOICE_LC : DMR_EVT_TERMINATOR, bs, slot);
        e.data_type = (uint8_t)dt; lc_fields(&e, lc);
        if (dt == 1) emit_call(rx, &e);
        else {
            call_t *c = &rx->call[slot == 2 ? 1 : 0];
            uint32_t t = now_ms(rx);
            if (c->valid || t - c->last_ms > 1500u) { c->valid = 0; c->last_ms = t; if (rx->cb) rx->cb(&e, rx->user); }
        }
        break;
    case 3:
        if (dmr_bptc19696_decode(info, lc) < 0) { rx->st.csbk_bad++; break; }
        {
            uint16_t crc = (uint16_t)(dmr_crc_ccitt(lc, 10) ^ 0xA5A5u);
            if (crc != (uint16_t)(lc[10] << 8 | lc[11])) { rx->st.csbk_bad++; break; }
        }
        rx->st.csbk_ok++;
        evt_init(rx, &e, DMR_EVT_CSBK, bs, slot);
        e.data_type = 3; e.flco = lc[0] & 0x3F; e.fid = lc[1];
        e.dst = (uint32_t)lc[4] << 16 | (uint32_t)lc[5] << 8 | lc[6];
        e.src = (uint32_t)lc[7] << 16 | (uint32_t)lc[8] << 8 | lc[9];
        if (rx->cb) rx->cb(&e, rx->user);
        break;
    default:
        break;
    }
    return 1;
}

static void lc_embedded(dmr_rx_t *rx, int slot_idx, int bs)
{
    emb_t *s = &rx->emb[slot_idx];
    uint8_t E[128];
    for (int f = 0; f < 4; ++f) for (int i = 0; i < 32; ++i) E[32 * f + i] = (uint8_t)((s->frag[f] >> (31 - i)) & 1);
    uint8_t M[8][16];
    for (int c = 0; c < 16; ++c) for (int r = 0; r < 8; ++r) M[r][c] = E[8 * c + r];
    for (int r = 0; r < 7; ++r) ham_fix(M[r], 16);                       /* one-bit repair per row, the checksum decides */
    uint8_t lc[9] = { 0 }; int k = 0; unsigned cs = 0;
    for (int r = 0; r < 7; ++r)
        for (int c = 0; c < 11; ++c) {
            if (r >= 2 && c == 10) { cs = cs << 1 | M[r][c]; continue; }
            lc[k >> 3] |= (uint8_t)(M[r][c] << (7 - (k & 7))); k++;
        }
    unsigned sum = 0; for (int i = 0; i < 9; ++i) sum += lc[i];
    if (sum % 31u != cs) { rx->st.lc_bad++; return; }
    rx->st.lc_ok++;
    int flco = lc[0] & 0x3F;
    if (flco != 0 && flco != 3) return;
    dmr_evt_t e; evt_init(rx, &e, DMR_EVT_VOICE_LC, bs, s->slot);
    e.embedded = 1; lc_fields(&e, lc);
    emit_call(rx, &e);
}

/* DMR AMBE interleave schedule: dibit i of a 36-dibit voice frame goes to bit 1 -> ambe_fr[W[i]][X[i]], bit 0 -> ambe_fr[Y[i]][Z[i]]
 * (the layout DSD uses for DMR, ETSI TS 102 361-1 annex B; DSD is ISC licensed, (C) 2010 DSD Author). */
static const uint8_t V_W[36] = { 0,1,0,1,0,1, 0,1,0,1,0,1, 0,1,0,1,0,1, 0,1,0,1,0,2, 0,2,0,2,0,2, 0,2,0,2,0,2 };
static const uint8_t V_X[36] = { 23,10,22,9,21,8, 20,7,19,6,18,5, 17,4,16,3,15,2, 14,1,13,0,12,10, 11,9,10,8,9,7, 8,6,7,5,6,4 };
static const uint8_t V_Y[36] = { 0,2,0,2,0,2, 0,2,0,3,0,3, 1,3,1,3,1,3, 1,3,1,3,1,3, 1,3,1,3,1,3, 1,3,1,3,1,3 };
static const uint8_t V_Z[36] = { 5,3,4,2,3,1, 2,0,1,13,0,12, 22,11,21,10,20,9, 19,8,18,7,17,6, 16,5,15,4,14,3, 13,2,12,1,11,0 };

/* the three AMBE+2 frames (72 bits each) of the burst whose mid field ends at counter S: frame 1 = dibits 0..35 of the first half,
 * frame 2 = its last 18 + the first 18 of the second half (it straddles the mid field), frame 3 = the last 36 */
static void extract_voice(dmr_rx_t *rx, int p, int pol, uint32_t S, uint8_t fr[3][4][24])
{
    memset(fr, 0, 3 * 4 * 24);
    for (int i = 0; i < 36; ++i) {
        uint8_t d1 = dib(rx, p, S - 78 + (uint32_t)i, pol);
        fr[0][V_W[i]][V_X[i]] = d1 >> 1; fr[0][V_Y[i]][V_Z[i]] = d1 & 1;
        uint8_t d3 = dib(rx, p, S + 18 + (uint32_t)i, pol);
        fr[2][V_W[i]][V_X[i]] = d3 >> 1; fr[2][V_Y[i]][V_Z[i]] = d3 & 1;
        uint8_t d2 = i < 18 ? dib(rx, p, S - 78 + 36 + (uint32_t)i, pol) : dib(rx, p, S + (uint32_t)(i - 18), pol);
        fr[1][V_W[i]][V_X[i]] = d2 >> 1; fr[1][V_Y[i]][V_Z[i]] = d2 & 1;
    }
}

static void emit_voice(dmr_rx_t *rx, int p, int pol, uint32_t S, int slot)
{
    if (!rx->vcb) return;
    uint8_t fr[3][4][24];
    extract_voice(rx, p, pol, S, fr);
    for (int f = 0; f < 3; ++f) rx->vcb(fr[f], slot, rx->vuser);
    rx->st.voice_frames += 3;
}

static void schedule_voice(dmr_rx_t *rx, int p, int pol, int type, int k, int slot, uint32_t S, uint32_t n, int miss, int conf)
{
    for (int i = 0; i < 8; ++i) if (!rx->pend[i].used) {
        pend_t *q = &rx->pend[i];
        q->used = 1; q->kind = PK_VOICE; q->p = (uint8_t)p; q->pol = (uint8_t)pol; q->type = (uint8_t)type; q->k = (uint8_t)k;
        q->slot = (uint8_t)slot; q->miss = (uint8_t)miss; q->conf = (uint8_t)conf; q->S = S; q->need = S + 54u; q->n = n;
        rx->chain_n[slot == 2 ? 1 : 0] = n;
        return;
    }
}

/* one burst of a voice call: check its mid field (sync for frame A, EMB for B..F), collect the embedded LC, hand the AMBE frames over,
 * and expect the next burst of this slot 288 dibits later. Stops after 4 bursts in a row that do not look like voice. */
static void decode_vframe(dmr_rx_t *rx, const pend_t *it)
{
    int si = it->slot == 2 ? 1 : 0;
    if (rx->last_n[si] && (int32_t)(it->n - rx->last_n[si]) > -700 && (int32_t)(it->n - rx->last_n[si]) < 700) return;   /* another chain has this burst: drop this one */
    uint8_t b[48];
    for (int k = 0; k < 24; ++k) {
        uint8_t d = dib(rx, it->p, it->S - 24 + (uint32_t)k, it->pol);
        b[2 * k] = d >> 1; b[2 * k + 1] = d & 1;
    }
    int ok = 0;
    emb_t *s = &rx->emb[si];
    if (it->k == 0) {
        uint64_t w = 0; for (int i = 0; i < 48; ++i) w = w << 1 | b[i];
        ok = __builtin_popcountll(w ^ SYNC_W[it->type == S_BSV || it->type == S_BSD ? S_BSV : S_MSV]) <= 8;
        if (ok) memset(s, 0, sizeof *s), s->slot = it->slot;
    } else {
        uint32_t w = 0;
        for (int i = 0; i < 8; ++i) w = w << 1 | b[i];
        for (int i = 0; i < 8; ++i) w = w << 1 | b[40 + i];
        int data;
        if (qr_decode(w, &data) >= 0 && (rx->cc < 0 || (data >> 3) == rx->cc)) {
            ok = 1;
            rx->st.emb_ok++;
            if (rx->cc < 0) rx->cc = data >> 3;
            if (it->k <= 4) {
                static const uint8_t want[4] = { 1, 3, 3, 2 };
                uint32_t f = 0;
                for (int i = 0; i < 32; ++i) f = f << 1 | b[8 + i];
                s->frag[it->k - 1] = f; s->ok[it->k - 1] = (data & 3) == want[it->k - 1];
                if (it->k == 4 && s->ok[0] && s->ok[1] && s->ok[2] && s->ok[3]) lc_embedded(rx, si, it->type == S_BSV || it->type == S_BSD);
            }
        } else if (it->k <= 4) s->ok[it->k - 1] = 0;
    }
    if (!it->conf) {
        /* first burst after a voice sync: the sync alone can be a chance match in noise or in a data channel, so the frames of burst A were
         * held back; the EMB of burst B (a 16 bit QR code, which a chance match rarely passes) confirms the call, or the chain is dropped */
        if (!ok) { rx->chain_n[si] = 0; rx->held_ok[si] = 0; return; }
        if (rx->held_ok[si] && rx->vcb) {
            for (int f = 0; f < 3; ++f) rx->vcb(rx->held[si][f], it->slot, rx->vuser);
            rx->st.voice_frames += 3;
        }
        rx->held_ok[si] = 0;
        rx->st.voice_calls++;
    }
    int miss = ok ? 0 : it->miss + 1;
    if (ok || it->miss < 2) { emit_voice(rx, it->p, it->pol, it->S, it->slot); rx->last_n[si] = it->n; }
    else if (rx->vcb) { for (int f = 0; f < 3; ++f) rx->vcb(NULL, it->slot, rx->vuser); }    /* lost burst while the chain waits: let the vocoder conceal it (keeps the timing) */
    if (miss < 10) schedule_voice(rx, it->p, it->pol, it->type, (it->k + 1) % 6, it->slot, it->S + 288u, it->n + 2880u, miss, 1);
    else rx->chain_n[si] = 0;
}

static void fill_bits(const dmr_rx_t *rx, const pend_t *it, int pol, uint8_t *bits, uint8_t *cach)
{
    for (int k = 0; k < 132; ++k) {
        uint8_t d = dib(rx, it->p, it->S - 78 + (uint32_t)k, pol);
        bits[2 * k] = d >> 1; bits[2 * k + 1] = d & 1;
    }
    for (int k = 0; k < 12; ++k) {
        uint8_t d = dib(rx, it->p, it->S - 90 + (uint32_t)k, pol);
        cach[2 * k] = d >> 1; cach[2 * k + 1] = d & 1;
    }
}

/* The data sync word is the voice sync word inverted, so one bit pattern has two readings: a data burst with the
 * normal polarity, or a voice frame A with the inverted one (and the reverse). The slot type (Golay) tells. */
static void decode_burst(dmr_rx_t *rx, const pend_t *it)
{
    int bs = it->type == S_BSD || it->type == S_BSV;
    int is_data = it->type == S_BSD || it->type == S_MSD;
    int pol_data = is_data ? it->pol : !it->pol, pol_voice = is_data ? !it->pol : it->pol;
    uint8_t bits[264], cach[24];
    fill_bits(rx, it, pol_data, bits, cach);
    if (decode_data_burst(rx, it, pol_data, bits, cach, bs)) { if (bs) rx->st.sync_bs_data++; else rx->st.sync_ms_data++; return; }
    if (bs) rx->st.sync_bs_voice++; else rx->st.sync_ms_voice++;
    /* voice sync = frame A of a superframe: follow the call (frames B..F, then the next A) 288 dibits apart per slot */
    fill_bits(rx, it, pol_voice, bits, cach);
    int slot = bs ? cach_slot(rx, cach, it->n) : 0;
    int si = slot == 2 ? 1 : 0;
    uint32_t cn = rx->chain_n[si];
    if (cn && (int32_t)(it->n - cn) > -80 && (int32_t)(it->n - cn) < 80) return;          /* the chain already covers this burst: it has/will decode it */
    if (rx->last_n[si] && (int32_t)(it->n - rx->last_n[si]) > -700 && (int32_t)(it->n - rx->last_n[si]) < 700) return;   /* same burst seen from another candidate */
    memset(&rx->emb[si], 0, sizeof(emb_t));
    rx->emb[si].slot = (uint8_t)slot;
    extract_voice(rx, it->p, pol_voice, it->S, rx->held[si]);     /* held back until burst B confirms the call */
    rx->held_ok[si] = 1;
    rx->st.voice_chains++;
    rx->last_n[si] = it->n;
    schedule_voice(rx, it->p, pol_voice, it->type, 1, slot, it->S + 288u, it->n + 2880u, 0, 0);
}

/* ---------------------------------------------------------------- 48 kHz symbol slicers */
static void tick48(dmr_rx_t *rx, float v)
{
    uint32_t n = rx->n48++;
    int p = (int)(n % NPH);
    ph_t *h = &rx->ph[p];
    h->mu += (v - h->mu) * ALPHA;
    float s = v - h->mu, a = fabsf(s);
    h->am += (a - h->am) * ALPHA;
    float t = h->am;
    uint8_t d = s > 0 ? (s > t ? 1 : 0) : (s < -t ? 3 : 2);
    h->sh = ((h->sh << 2) | d) & MASK48;
    h->ring[h->cnt & (RING - 1)] = d;
    h->cnt++;

    if (h->cnt >= 24) {
        for (int pol = 0; pol < 2; ++pol)          /* the BS/MS data sync is the voice sync inverted: ties go to pol 0 */
            for (int ty = 0; ty < 4; ++ty) {
                uint64_t x = h->sh ^ SYNC_W[ty] ^ (pol ? 0xAAAAAAAAAAAAull : 0);
                int dist = __builtin_popcountll(x);
                if (dist > SYNC_TOL) continue;
                cand_t *c = &rx->cand;
                if (!c->active) { memset(c, 0, sizeof *c); c->active = 1; c->d = 99; }
                c->last_n = n;
                if (dist < c->d) { c->d = (uint8_t)dist; c->p = (uint8_t)p; c->pol = (uint8_t)pol; c->type = (uint8_t)ty; c->best_n = n; c->best_cnt = h->cnt; }
            }
    }
    /* a group of neighbouring phases has ended: keep its best member and schedule the burst decode */
    if (rx->cand.active && n - rx->cand.last_n > 11u) {
        cand_t *c = &rx->cand;
        for (int i = 0; i < 8; ++i) if (!rx->pend[i].used) {
            pend_t *q = &rx->pend[i];
            q->used = 1; q->kind = PK_SYNC; q->p = c->p; q->pol = c->pol; q->type = c->type; q->k = 0; q->slot = 0;
            q->S = c->best_cnt; q->need = c->best_cnt + 54u; q->n = c->best_n;
            break;
        }
        c->active = 0;
    }
    for (int i = 0; i < 8; ++i) {
        pend_t *q = &rx->pend[i];
        if (!q->used || q->p != p || (int32_t)(h->cnt - q->need) < 0) continue;
        if (q->kind == PK_SYNC) decode_burst(rx, q); else decode_vframe(rx, q);
        q->used = 0;
    }
}

/* ---------------------------------------------------------------- front end */
static void design(float *h, int n, float fc, float fs)
{
    int mid = n / 2; double sum = 0;
    for (int i = 0; i < n; ++i) {
        double x = i - mid;
        double s = x == 0 ? 2 * fc / fs : sin(2 * M_PI * fc / fs * x) / (M_PI * x);
        double w = 0.54 - 0.46 * cos(2 * M_PI * i / (n - 1));
        h[i] = (float)(s * w); sum += h[i];
    }
    for (int i = 0; i < n; ++i) h[i] = (float)(h[i] / sum);
}

#define AFC_MAX 7000.0f
static void afc_set(dmr_rx_t *rx, float hz)
{
    if (hz > AFC_MAX) hz = AFC_MAX;
    if (hz < -AFC_MAX) hz = -AFC_MAX;
    rx->afc_hz = hz;
    const double w = -2.0 * M_PI * (double)hz / 32000.0;      /* mix the carrier at +hz down to 0 */
    rx->nco_dc = (float)cos(w); rx->nco_ds = (float)sin(w);
    if (rx->nco_c == 0 && rx->nco_s == 0) { rx->nco_c = 1; rx->nco_s = 0; }
}

void dmr_rx_reset(dmr_rx_t *rx)
{
    memset(rx->ch_i, 0, sizeof rx->ch_i); memset(rx->ch_q, 0, sizeof rx->ch_q);
    memset(rx->po_d, 0, sizeof rx->po_d);
    rx->pi = rx->pq = rx->yprev = 0; rx->have_prev = 0; rx->t3 = 0; rx->m = 0;
    rx->afc_sum = 0; rx->afc_n = 0; rx->afc_idle = 0; rx->afc_k = 0; rx->afc_ok0 = rx->st.bursts_ok;
    rx->afc_once = 0; rx->afc_good_hz = 0;                       /* a new dial frequency: the old offset means nothing */
    afc_set(rx, 0);
    memset(rx->ph, 0, sizeof rx->ph); memset(&rx->cand, 0, sizeof rx->cand); memset(rx->pend, 0, sizeof rx->pend);
    memset(rx->call, 0, sizeof rx->call); memset(rx->emb, 0, sizeof rx->emb); rx->chain_n[0] = rx->chain_n[1] = 0; rx->last_n[0] = rx->last_n[1] = 0;
    rx->cc = -1; rx->have_sync = 0; rx->inv = 0; rx->tc_ref = -1; rx->tc_conf = 0;
}

dmr_rx_t *dmr_rx_create(float fs_hz, dmr_cb_t cb, void *user)
{
    (void)fs_hz;
    dmr_rx_t *rx = calloc(1, sizeof *rx);
    if (!rx) return NULL;
    rx->cb = cb; rx->user = user;
    design(rx->ch_h, CH_TAPS, 4200.f, 32000.f);
    design(rx->po_h, PO_TAPS, 2400.f, 32000.f);
    rx->nco_c = 1;
    dmr_rx_reset(rx);
    return rx;
}
void dmr_rx_destroy(dmr_rx_t *rx) { free(rx); }

void dmr_rx_process(dmr_rx_t *rx, const int16_t *iq, size_t n)
{
    for (size_t k = 0; k < n; ++k) {
        rx->st.samples++;
        {   /* AFC mixer: rotate by the NCO, keep its magnitude at 1 */
            const float xi = (float)iq[2 * k], xq = (float)iq[2 * k + 1];
            rx->ch_i[rx->ch_pos] = xi * rx->nco_c - xq * rx->nco_s;
            rx->ch_q[rx->ch_pos] = xi * rx->nco_s + xq * rx->nco_c;
            const float nc = rx->nco_c * rx->nco_dc - rx->nco_s * rx->nco_ds, ns = rx->nco_c * rx->nco_ds + rx->nco_s * rx->nco_dc;
            const float g = 1.5f - 0.5f * (nc * nc + ns * ns);
            rx->nco_c = nc * g; rx->nco_s = ns * g;
        }
        float fi = 0, fq = 0;
        for (int j = 0, idx = rx->ch_pos; j < CH_TAPS; ++j) {
            fi += rx->ch_h[j] * rx->ch_i[idx]; fq += rx->ch_h[j] * rx->ch_q[idx];
            if (--idx < 0) idx = CH_TAPS - 1;
        }
        if (++rx->ch_pos >= CH_TAPS) rx->ch_pos = 0;
        float dre = fi * rx->pi + fq * rx->pq, dim = fq * rx->pi - fi * rx->pq;
        rx->pi = fi; rx->pq = fq;
        float d = (dre == 0 && dim == 0) ? 0 : atan2f(dim, dre);
        rx->afc_sum += d;
        if (++rx->afc_n >= 8192u) {                    /* every 256 ms */
            const uint32_t okn = rx->st.bursts_ok - rx->afc_ok0;
            rx->afc_ok0 = rx->st.bursts_ok;
            if (okn >= 3u) {                           /* locked: pull the NCO onto the mean frequency */
                const float off = (float)(rx->afc_sum / rx->afc_n * (32000.0 / (2.0 * M_PI)));
                afc_set(rx, rx->afc_hz + 0.6f * off);
                rx->afc_good_hz = rx->afc_hz; rx->afc_idle = 0; rx->afc_once = 1;
            } else if (++rx->afc_idle >= (rx->afc_once ? 4u * 20u : 4u * 3u)) {   /* no bursts for 3 s (20 s once it has locked: a repeater is idle between calls): try the next offset */
                static const float sweep[] = { 0.f, 2500.f, -2500.f, 5000.f, -5000.f, 7000.f, -7000.f };
                rx->afc_k = (rx->afc_k + 1) % 7;
                afc_set(rx, rx->afc_good_hz + sweep[rx->afc_k]);
                rx->afc_idle = rx->afc_once ? 4u * 20u - 4u : 8u;      /* next one after about 1 s */
            }
            rx->afc_sum = 0; rx->afc_n = 0;
        }
        rx->po_d[rx->po_pos] = d;
        float y = 0;
        for (int j = 0, idx = rx->po_pos; j < PO_TAPS; ++j) {
            y += rx->po_h[j] * rx->po_d[idx];
            if (--idx < 0) idx = PO_TAPS - 1;
        }
        if (++rx->po_pos >= PO_TAPS) rx->po_pos = 0;
        /* 48 kHz outputs at 2/3-sample steps: linear interpolation between y[m-1] and y[m] */
        uint32_t m = rx->m++;
        if (rx->have_prev) {
            while (rx->t3 <= 3u * m) {
                float fr = (float)((int32_t)(rx->t3 - 3u * (m - 1u))) * (1.0f / 3.0f);
                tick48(rx, rx->yprev + (y - rx->yprev) * fr);
                rx->t3 += 2u;
            }
        } else rx->t3 = 3u * m;
        rx->yprev = y; rx->have_prev = 1;
        if (rx->m >= (1u << 24)) { rx->m -= 1u << 24; rx->t3 -= 3u << 24; }     /* keep the counters small */
    }
}

void dmr_rx_set_voice_cb(dmr_rx_t *rx, dmr_voice_cb_t cb, void *user) { rx->vcb = cb; rx->vuser = user; }
void dmr_rx_get_stats(const dmr_rx_t *rx, dmr_stats_t *st) { *st = rx->st; }
int dmr_rx_colour_code(const dmr_rx_t *rx) { return rx->cc >= 0 ? rx->cc : 255; }
uint32_t dmr_rx_ms_since_sync(const dmr_rx_t *rx) { return rx->have_sync ? now_ms(rx) - rx->last_sync_ms : 0xFFFFFFFFu; }
int dmr_rx_inverted(const dmr_rx_t *rx) { return rx->inv; }
int dmr_rx_afc_hz(const dmr_rx_t *rx) { return (int)rx->afc_hz; }
