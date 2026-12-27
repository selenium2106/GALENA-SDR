/* p25_rx.c — APCO P25 phase 1 receiver. See p25_rx.h for the chain and the references. GPLv3. */
#include "p25_rx.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

#define NPH        10                 /* sampling phases per symbol (48 kHz / 4800 Bd) */
#define RING       1024               /* dibits kept per phase: an LDU is 864 */
#define CH_TAPS    33
#define PO_TAPS    25
#define SYNC_TOL   6
#define MASK48     0xFFFFFFFFFFFFull
#define ALPHA      (1.0f / 128.0f)
#define FRAME_SYNC 0x5575F5FF77FFull   /* 24 dibits, first sent = most significant; +3 = 01 */

/* ------------------------------------------------------------------ GF(64), x^6 + x + 1 */
static uint8_t gexp[126], glog[64];
static int gf_ready;
static void gf_init(void)
{
    if (gf_ready) return;
    int x = 1;
    for (int i = 0; i < 63; ++i) { gexp[i] = (uint8_t)x; glog[x] = (uint8_t)i; x <<= 1; if (x & 64) x ^= 0x43; }
    for (int i = 63; i < 126; ++i) gexp[i] = gexp[i - 63];
    gf_ready = 1;
}
static inline uint8_t gmul(uint8_t a, uint8_t b) { return (a && b) ? gexp[glog[a] + glog[b]] : 0; }
static inline uint8_t gdiv(uint8_t a, uint8_t b) { return (a && b) ? gexp[glog[a] + 63 - glog[b]] : 0; }

/* Berlekamp-Massey + Chien + Forney on a 63-symbol word, r[0] = coefficient of x^62, roots alpha^1..alpha^nroots.
 * binary: the symbols are bits (the error value is always 1). Returns the number of corrected symbols, -1 if not correctable. */
static int rs_core(uint8_t *r, int nroots, int binary)
{
    gf_init();
    uint8_t s[24]; int any = 0;
    for (int j = 0; j < nroots; ++j) {
        uint8_t acc = 0;
        for (int i = 0; i < 63; ++i) if (r[i]) acc ^= gexp[(glog[r[i]] + (j + 1) * (62 - i)) % 63];
        s[j] = acc; any |= acc;
    }
    if (!any) return 0;
    uint8_t lam[26] = {1}, b[26] = {1}, t[26];
    int L = 0, m = 1; uint8_t bb = 1;
    for (int n = 0; n < nroots; ++n) {
        uint8_t d = s[n];
        for (int i = 1; i <= L; ++i) d ^= gmul(lam[i], s[n - i]);
        if (!d) { ++m; continue; }
        const uint8_t coef = gdiv(d, bb);
        if (2 * L <= n) {
            memcpy(t, lam, sizeof t);
            for (int i = 0; i + m < 26; ++i) lam[i + m] ^= gmul(coef, b[i]);
            L = n + 1 - L; memcpy(b, t, sizeof b); bb = d; m = 1;
        } else {
            for (int i = 0; i + m < 26; ++i) lam[i + m] ^= gmul(coef, b[i]);
            ++m;
        }
    }
    if (L == 0 || L > nroots / 2) return -1;
    int pos[12], np = 0;
    for (int p = 0; p < 63 && np <= L; ++p) {                      /* error at power p: lam(alpha^-p) = 0 */
        uint8_t acc = 0;
        for (int i = 0; i <= L; ++i) if (lam[i]) acc ^= gexp[(glog[lam[i]] + (63 - p) * i) % 63];
        if (!acc) { if (np < 12) pos[np] = p; ++np; }
    }
    if (np != L) return -1;
    uint8_t om[24];                                                /* omega = s(x) lam(x) mod x^nroots */
    for (int k = 0; k < nroots; ++k) { uint8_t a = 0; for (int i = 0; i <= k && i <= L; ++i) a ^= gmul(lam[i], s[k - i]); om[k] = a; }
    for (int e = 0; e < np; ++e) {
        const int p = pos[e];
        uint8_t val = 1;
        if (!binary) {
            uint8_t num = 0, den = 0;
            for (int k = 0; k < nroots; ++k) if (om[k]) num ^= gexp[(glog[om[k]] + (63 - p) * k) % 63];
            for (int i = 1; i <= L; i += 2) if (lam[i]) den ^= gexp[(glog[lam[i]] + (63 - p) * (i - 1)) % 63];
            if (!den) return -1;
            val = gdiv(num, den);                                  /* fcr = 1: X^(1-fcr) = 1 */
        }
        r[62 - p] ^= val;
    }
    for (int j = 0; j < nroots; ++j) {                             /* verify */
        uint8_t acc = 0;
        for (int i = 0; i < 63; ++i) if (r[i]) acc ^= gexp[(glog[r[i]] + (j + 1) * (62 - i)) % 63];
        if (acc) return -1;
    }
    return np;
}

int p25_rs_decode(uint8_t r[63], int nroots) { uint8_t c[63]; memcpy(c, r, 63); int n = rs_core(c, nroots, 0); if (n >= 0) memcpy(r, c, 63); return n; }

/* generator of the RS code: prod (x - alpha^j), j = 1..nroots */
static void rs_gen(uint8_t *g, int nroots)
{
    gf_init();
    memset(g, 0, 25); g[0] = 1;                                    /* g[i] = coefficient of x^i */
    for (int j = 1; j <= nroots; ++j)
        for (int i = nroots; i >= 0; --i) g[i] = (uint8_t)(gmul(g[i], gexp[j]) ^ (i ? g[i - 1] : 0));
}
void p25_rs_encode(uint8_t r[63], int nroots)
{
    uint8_t g[25], rem[25] = {0};
    rs_gen(g, nroots);
    for (int i = 0; i < 63 - nroots; ++i) {                        /* systematic: remainder of m(x) x^nroots mod g */
        const uint8_t f = r[i] ^ rem[nroots - 1];
        memmove(rem + 1, rem, (size_t)nroots - 1); rem[0] = 0;
        if (f) for (int k = 0; k < nroots; ++k) rem[k] ^= gmul(f, g[k]);
    }
    for (int k = 0; k < nroots; ++k) r[63 - nroots + k] = rem[nroots - 1 - k];
}

/* ------------------------------------------------------------------ NID: BCH(63,16,23) = NAC (12) + DUID (4) + 47 parity */
static const uint8_t DUID_OK[16] = { 1,0,0,1,0,1,0,1,0,0,1,0,1,0,0,1 };   /* 0 HDU, 3 TDU, 5 LDU1, 7 TSDU, A LDU2, C PDU, F TDULC */

int p25_bch_nid_decode(const uint8_t bits[64], int *nac, int *duid)
{
    uint8_t c[63];
    for (int i = 0; i < 63; ++i) c[i] = bits[i] & 1;
    const int n = rs_core(c, 22, 1);
    if (n < 0 || n > 11) return -1;
    int v = 0;
    for (int i = 0; i < 16; ++i) v = (v << 1) | c[i];
    if (nac) *nac = v >> 4;
    if (duid) *duid = v & 15;
    return n;
}

void p25_bch_nid_encode(int nac, int duid, uint8_t bits[64])
{
    gf_init();
    /* g(x) = product of the minimal polynomials of alpha^1,3,5,7,9,11,13,15,21 (degree 47) */
    static const uint8_t reps[9] = { 1, 3, 5, 7, 9, 11, 13, 15, 21 };
    uint8_t g[64] = {1}; int deg = 0;
    for (int q = 0; q < 9; ++q) {
        int k = reps[q];
        do {
            uint8_t root = gexp[k];
            for (int i = deg + 1; i >= 0; --i) g[i] = (uint8_t)(gmul(g[i], root) ^ (i ? g[i - 1] : 0));
            ++deg;
            k = (k * 2) % 63;
        } while (k != reps[q]);
    }
    uint8_t rem[48] = {0};
    const int d = ((nac & 0xFFF) << 4) | (duid & 15);
    for (int i = 15; i >= 0; --i) {
        const uint8_t bit = (uint8_t)((d >> i) & 1);
        const uint8_t f = bit ^ rem[46];
        memmove(rem + 1, rem, 46); rem[0] = 0;
        if (f) for (int k = 0; k < 47; ++k) rem[k] ^= g[k];
        bits[15 - i] = bit;
    }
    for (int k = 0; k < 47; ++k) bits[16 + k] = rem[46 - k];
    bits[63] = 0;
}

/* ------------------------------------------------------------------ small codes */
static const uint8_t HMG_ENC[64] = {
     0, 12, 3, 15, 7, 11, 4, 8, 11, 7, 8, 4, 12, 0, 15, 3,
    13, 1, 14, 2, 10, 6, 9, 5, 6, 10, 5, 9, 1, 13, 2, 14,
    14, 2, 13, 1, 9, 5, 10, 6, 5, 9, 6, 10, 2, 14, 1, 13,
     3, 15, 0, 12, 4, 8, 7, 11, 8, 4, 11, 7, 15, 3, 12, 0 };
static const uint8_t HMG_DEC[16] = { 0, 0, 0, 2, 0, 0, 0, 4, 0, 0, 0, 8, 1, 16, 32, 0 };

uint16_t p25_crc16(const uint8_t *d, size_t n)
{
    uint32_t crc = 0;
    for (size_t i = 0; i < n * 8; ++i) {
        crc = ((crc << 1) | (uint32_t)((d[i >> 3] >> (7 - (i & 7))) & 1)) & 0x1FFFF;
        if (crc & 0x10000) crc = (crc & 0xFFFF) ^ 0x1021;
    }
    return (uint16_t)((crc ^ 0xFFFF) & 0xFFFF);
}

/* TSBK block: 196 bits, de-interleaved into 49 four-bit words, rate 1/2 trellis (4 states, state = the last dibit) */
static const uint8_t T_NEXT[4][4] = { {2, 12, 1, 15}, {14, 0, 13, 3}, {9, 7, 10, 4}, {5, 11, 6, 8} };
static uint8_t t_tab[196];
static int t_tab_ready;
static void trellis_tab(void)
{
    /* the 196 bits are read 4 at a time: 0..3, 52..55, 100..103, 148..151, then 4..7, 56..59 ... and finally 48..51 (OP25 / wireshark p25cai) */
    static const uint8_t base[4] = { 0, 52, 100, 148 };
    int k = 0;
    for (int row = 0; row < 12; ++row)
        for (int col = 0; col < 4; ++col)
            for (int i = 0; i < 4; ++i) t_tab[k++] = (uint8_t)(base[col] + row * 4 + i);
    t_tab[192] = 48; t_tab[193] = 49; t_tab[194] = 50; t_tab[195] = 51;
    t_tab_ready = 1;
}

int p25_tsbk_trellis(const uint8_t bits[196], uint8_t out[12])
{
    if (!t_tab_ready) trellis_tab();
    int pm[4] = { 0, 1000, 1000, 1000 };
    uint8_t from[49][4];
    for (int k = 0; k < 49; ++k) {
        const uint8_t cw = (uint8_t)((bits[t_tab[4 * k]] << 3) | (bits[t_tab[4 * k + 1]] << 2) | (bits[t_tab[4 * k + 2]] << 1) | bits[t_tab[4 * k + 3]]);
        int nm[4] = { 100000, 100000, 100000, 100000 };
        for (int s = 0; s < 4; ++s)
            for (int j = 0; j < 4; ++j) {
                const int m = pm[s] + __builtin_popcount((unsigned)(cw ^ T_NEXT[s][j]));
                if (m < nm[j]) { nm[j] = m; from[k][j] = (uint8_t)s; }
            }
        memcpy(pm, nm, sizeof pm);
    }
    int best = 0;
    for (int j = 1; j < 4; ++j) if (pm[j] < pm[best]) best = j;
    uint8_t dib[49];
    int st = best;
    for (int k = 48; k >= 0; --k) { dib[k] = (uint8_t)st; st = from[k][st]; }
    memset(out, 0, 12);
    for (int d = 0; d < 48; ++d) out[d >> 2] |= (uint8_t)(dib[d] << (6 - 2 * (d & 3)));
    return pm[best];
}

/* ------------------------------------------------------------------ frame layout (bit positions in the 1728-bit LDU, status bits included) */
static const uint16_t LS_BITS[240] = {
     410,  411,  412,  413,  414,  415,  416,  417,  418,  419,  420,  421,
     422,  423,  424,  425,  426,  427,  428,  429,  432,  433,  434,  435,
     436,  437,  438,  439,  440,  441,  442,  443,  444,  445,  446,  447,
     448,  449,  450,  451,  600,  601,  602,  603,  604,  605,  606,  607,
     608,  609,  610,  611,  612,  613,  614,  615,  616,  617,  618,  619,
     620,  621,  622,  623,  624,  625,  626,  627,  628,  629,  630,  631,
     632,  633,  634,  635,  636,  637,  638,  639,  788,  789,  792,  793,
     794,  795,  796,  797,  798,  799,  800,  801,  802,  803,  804,  805,
     806,  807,  808,  809,  810,  811,  812,  813,  814,  815,  816,  817,
     818,  819,  820,  821,  822,  823,  824,  825,  826,  827,  828,  829,
     978,  979,  980,  981,  982,  983,  984,  985,  986,  987,  988,  989,
     990,  991,  992,  993,  994,  995,  996,  997,  998,  999, 1000, 1001,
    1002, 1003, 1004, 1005, 1008, 1009, 1010, 1011, 1012, 1013, 1014, 1015,
    1016, 1017, 1018, 1019, 1168, 1169, 1170, 1171, 1172, 1173, 1174, 1175,
    1176, 1177, 1178, 1179, 1180, 1181, 1182, 1183, 1184, 1185, 1186, 1187,
    1188, 1189, 1190, 1191, 1192, 1193, 1194, 1195, 1196, 1197, 1198, 1199,
    1200, 1201, 1202, 1203, 1204, 1205, 1206, 1207, 1356, 1357, 1358, 1359,
    1360, 1361, 1362, 1363, 1364, 1365, 1368, 1369, 1370, 1371, 1372, 1373,
    1374, 1375, 1376, 1377, 1378, 1379, 1380, 1381, 1382, 1383, 1384, 1385,
    1386, 1387, 1388, 1389, 1390, 1391, 1392, 1393, 1394, 1395, 1396, 1397,
};
static const uint16_t VOICE_LO[9] = { 114, 262, 452, 640, 830, 1020, 1208, 1398, 1578 };

/* IMBE interleave (DSD, ISC): dibit i of a voice frame -> bit 1 to imbe_fr[W][X], bit 0 to imbe_fr[Y][Z] */
static const uint8_t I_W[72] = { 0,2,4,1,3,5, 0,2,4,1,3,6, 0,2,4,1,3,6, 0,2,4,1,3,6, 0,2,4,1,3,6, 0,2,4,1,3,6,
                                 0,2,5,1,3,6, 0,2,5,1,3,6, 0,2,5,1,3,7, 0,2,5,1,3,7, 0,2,5,1,4,7, 0,3,5,2,4,7 };
static const uint8_t I_X[72] = { 22,20,10,20,18,0, 20,18,8,18,16,13, 18,16,6,16,14,11, 16,14,4,14,12,9, 14,12,2,12,10,7, 12,10,0,10,8,5,
                                 10,8,13,8,6,3, 8,6,11,6,4,1, 6,4,9,4,2,6, 4,2,7,2,0,4, 2,0,5,0,13,2, 0,21,3,21,11,0 };
static const uint8_t I_Y[72] = { 1,3,5,0,2,4, 1,3,6,0,2,4, 1,3,6,0,2,4, 1,3,6,0,2,4, 1,3,6,0,2,4, 1,3,6,0,2,5,
                                 1,3,6,0,2,5, 1,3,6,0,2,5, 1,3,6,0,2,5, 1,3,7,0,2,5, 1,4,7,0,3,5, 2,4,7,1,3,5 };
static const uint8_t I_Z[72] = { 21,19,1,21,19,9, 19,17,14,19,17,7, 17,15,12,17,15,5, 15,13,10,15,13,3, 13,11,8,13,11,1, 11,9,6,11,9,14,
                                 9,7,4,9,7,12, 7,5,2,7,5,10, 5,3,0,5,3,8, 3,1,5,3,1,6, 1,14,3,1,22,4, 22,12,1,22,20,2 };

/* ------------------------------------------------------------------ receiver */
typedef struct { float mu, am; uint64_t sh; uint32_t cnt; uint8_t ring[RING]; } ph_t;
typedef struct { uint8_t active, p, pol, d; uint32_t last_n, best_cnt; } cand_t;
enum { PK_NID = 1, PK_FRAME };
typedef struct { uint8_t used, kind, p, pol, duid; uint16_t nac; uint32_t S, need; } pend_t;
typedef struct { uint32_t base, step; uint8_t tdma, valid; } iden_t;

struct p25_rx {
    p25_cb_t cb; void *user;
    p25_voice_cb_t vcb; void *vuser;
    float ch_i[CH_TAPS], ch_q[CH_TAPS], ch_h[CH_TAPS]; int ch_pos;
    float po_d[PO_TAPS], po_h[PO_TAPS]; int po_pos;
    float pi, pq, yprev; int have_prev;
    float nco_c, nco_s, nco_dc, nco_ds;
    float afc_hz, afc_good_hz;
    double afc_sum; uint32_t afc_n, afc_ok0, afc_idle; int afc_k, afc_once;
    uint32_t t3, m, n48;
    ph_t ph[NPH];
    cand_t cand;
    pend_t pend[6];
    int nac; int last_nac_evt;
    uint32_t last_ms; int have_frame;
    iden_t iden[16];
    p25_stats_t st;
};

static uint32_t now_ms(const p25_rx_t *rx) { return (uint32_t)(((uint64_t)rx->st.samples * 1000u) / 32000u); }

static void emit(p25_rx_t *rx, p25_evt_t *e) { e->nac = (uint16_t)(rx->nac < 0 ? 0 : rx->nac); if (rx->cb) rx->cb(e, rx->user); }

static uint32_t chan_freq(const p25_rx_t *rx, unsigned chan)
{
    const iden_t *t = &rx->iden[(chan >> 12) & 15];
    if (!t->valid) return 0;
    unsigned n = chan & 0xFFF;
    if (t->tdma > 1) n /= t->tdma;
    return t->base + t->step * n;
}
uint32_t p25_rx_channel_freq(const p25_rx_t *rx, unsigned chan) { return chan_freq(rx, chan); }

/* dibit i of the frame that started 24 dibits before S (S = the ring count right after the sync), with the polarity fixed */
static inline uint8_t fdib(const p25_rx_t *rx, const pend_t *q, unsigned i)
{
    return (uint8_t)(rx->ph[q->p].ring[(q->S - 24u + i) & (RING - 1)] ^ (q->pol ? 2 : 0));
}
static inline int fbit(const uint8_t *fr, unsigned b) { return (fr[b >> 1] >> (1 - (b & 1))) & 1; }

/* ---- TSBK */
static void tsbk_event(p25_rx_t *rx, const uint8_t *b)
{
    p25_evt_t e; memset(&e, 0, sizeof e);
    const unsigned op = b[0] & 0x3F, mfid = b[1];
    e.opcode = (uint8_t)op; e.mfid = (uint8_t)mfid; memcpy(e.arg, b + 2, 8);
    if (mfid == 0) {
        switch (op) {
        case 0x00:                                  /* group voice channel grant: opts, channel, group, source */
            e.kind = P25_EVT_GRANT; e.group = 1; e.svc = b[2]; e.chan = (uint16_t)((b[3] << 8) | b[4]);
            e.dst = (uint32_t)((b[5] << 8) | b[6]); e.src = (uint32_t)((b[7] << 16) | (b[8] << 8) | b[9]);
            e.freq_hz = chan_freq(rx, e.chan); rx->st.grants++; emit(rx, &e); return;
        case 0x02: {                                /* group voice channel grant update: two (channel, group) pairs */
            for (int k = 0; k < 2; ++k) {
                p25_evt_t g; memset(&g, 0, sizeof g);
                g.kind = P25_EVT_GRANT; g.opcode = (uint8_t)op; g.group = 1;
                g.chan = (uint16_t)((b[2 + 4 * k] << 8) | b[3 + 4 * k]); g.dst = (uint32_t)((b[4 + 4 * k] << 8) | b[5 + 4 * k]);
                if (!g.dst && !g.chan) continue;
                g.freq_hz = chan_freq(rx, g.chan); rx->st.grants++; emit(rx, &g);
            }
            return; }
        case 0x03:                                  /* group voice channel grant update, explicit: opts, tx channel, rx channel, group */
            e.kind = P25_EVT_GRANT; e.group = 1; e.svc = b[2]; e.chan = (uint16_t)((b[4] << 8) | b[5]);
            e.dst = (uint32_t)((b[8] << 8) | b[9]); e.freq_hz = chan_freq(rx, e.chan); rx->st.grants++; emit(rx, &e); return;
        case 0x3D: case 0x34: case 0x33: {          /* identifier update: iden (4), ..., spacing (10 bits, 125 Hz), base (32 bits, 5 Hz) */
            iden_t *t = &rx->iden[b[2] >> 4];
            const unsigned sp = (unsigned)(((b[4] & 3) << 8) | b[5]);
            t->base = (((uint32_t)b[6] << 24) | ((uint32_t)b[7] << 16) | ((uint32_t)b[8] << 8) | b[9]) * 5u;
            t->step = sp * 125u; t->valid = 1; t->tdma = 1;
            if (op == 0x33) { static const uint8_t spc[6] = { 1, 1, 1, 2, 4, 2 }; const unsigned ct = b[2] & 15; t->tdma = ct < 6 ? spc[ct] : 1; }
            e.kind = P25_EVT_TSBK; emit(rx, &e); return; }
        case 0x3A:                                  /* RFSS status: sysid (12), rfss, site, channel (16), service class */
            e.kind = P25_EVT_SITE; e.sysid = (uint16_t)(((b[3] & 0x0F) << 8) | b[4]); e.rfss = b[5]; e.site = b[6];
            e.chan = (uint16_t)((b[7] << 8) | b[8]); e.freq_hz = chan_freq(rx, e.chan); emit(rx, &e); return;
        case 0x3B:                                  /* network status: wacn (20), sysid (12), channel (16), service class */
            e.kind = P25_EVT_SITE; e.wacn = ((uint32_t)b[3] << 12) | ((uint32_t)b[4] << 4) | (b[5] >> 4);
            e.sysid = (uint16_t)(((b[5] & 0x0F) << 8) | b[6]); e.chan = (uint16_t)((b[7] << 8) | b[8]); e.freq_hz = chan_freq(rx, e.chan);
            emit(rx, &e); return;
        default: break;
        }
    }
    e.kind = P25_EVT_TSBK; emit(rx, &e);
}

static void decode_tsdu(p25_rx_t *rx, const uint8_t *fr, unsigned ndib)
{
    /* data bits without the status symbols, from the start of the frame */
    uint8_t bv[2 * 480]; unsigned nb = 0;           /* on the stack: DTCM is nearly full */
    for (unsigned d = 0; d < ndib && 2 * nb + 2 <= sizeof bv; ++d) {
        if ((d + 1) % 36 == 0) continue;
        bv[nb++] = (uint8_t)(fr[d] >> 1); bv[nb++] = (uint8_t)(fr[d] & 1);
    }
    unsigned blocks = nb > 112 ? (nb - 112) / 196 : 0;
    if (blocks > 3) blocks = 3;
    for (unsigned k = 0; k < blocks; ++k) {
        uint8_t out[12];
        const int err = p25_tsbk_trellis(bv + 112 + 196 * k, out);
        if (err > 30 || p25_crc16(out, 12) != 0) { rx->st.tsbk_bad++; break; }
        rx->st.tsbk_ok++;
        tsbk_event(rx, out);
        if (out[0] & 0x80) break;                  /* last block */
    }
}

/* ---- LDU: link control / encryption sync */
static int ldu_hexwords(const uint8_t *fr, uint8_t hb[63])
{
    int fail = 0;
    memset(hb, 0, 63);
    for (int i = 0; i < 24; ++i) {
        unsigned cw = 0;
        for (int j = 0; j < 10; ++j) cw = (cw << 1) | (unsigned)fbit(fr, LS_BITS[10 * i + j]);
        const unsigned dat = cw >> 4, par = cw & 15;
        const unsigned fix = dat ^ HMG_DEC[HMG_ENC[dat] ^ par];
        if (cw != ((fix << 4) | HMG_ENC[fix])) ++fail;
        hb[39 + i] = (uint8_t)fix;
    }
    return fail;
}

static void deliver_voice(p25_rx_t *rx, const uint8_t *fr)
{
    if (!rx->vcb) return;
    for (int v = 0; v < 9; ++v) {
        uint8_t imbe[8][23];
        memset(imbe, 0, sizeof imbe);
        unsigned k = 0;
        for (unsigned d = VOICE_LO[v] >> 1; k < 72; ++d) {
            if (d % 36 == 35) continue;               /* status symbol */
            const uint8_t x = fr[d];
            imbe[I_W[k]][I_X[k]] = (uint8_t)(x >> 1);
            imbe[I_Y[k]][I_Z[k]] = (uint8_t)(x & 1);
            ++k;
        }
        rx->vcb(imbe, rx->vuser);
        rx->st.voice_frames++;
    }
}

static void decode_ldu(p25_rx_t *rx, const uint8_t *fr, int second)
{
    uint8_t hb[63];
    const int fail = ldu_hexwords(fr, hb);
    p25_evt_t e; memset(&e, 0, sizeof e);
    int ok = 0;
    if (fail < 8) {
        uint8_t w[63]; memcpy(w, hb, 63);
        if (!second) {
            if (p25_rs_decode(w, 12) >= 0) {           /* RS(24,12,13) */
                ok = 1;
                uint8_t lc[9];
                for (int i = 0, j = 39; i < 9; i += 3, j += 4) {
                    lc[i] = (uint8_t)((w[j] << 2) | (w[j + 1] >> 4));
                    lc[i + 1] = (uint8_t)(((w[j + 1] & 15) << 4) | (w[j + 2] >> 2));
                    lc[i + 2] = (uint8_t)(((w[j + 2] & 3) << 6) | w[j + 3]);
                }
                const int pb = lc[0] >> 7, sf = (lc[0] >> 6) & 1, lco = lc[0] & 0x3F;
                if (!pb && !sf && (lco == 0 || lco == 3)) {
                    e.kind = P25_EVT_CALL; e.opcode = (uint8_t)lco; e.mfid = lc[1]; e.svc = lc[2];
                    if (lco == 0) { e.group = 1; e.dst = (uint32_t)((lc[4] << 8) | lc[5]); }
                    else { e.group = 0; e.dst = (uint32_t)((lc[3] << 16) | (lc[4] << 8) | lc[5]); }
                    e.src = (uint32_t)((lc[6] << 16) | (lc[7] << 8) | lc[8]);
                    emit(rx, &e);
                }
            }
        } else if (p25_rs_decode(w, 8) >= 0) {         /* RS(24,16,9): MI (72), alg (8), key id (16) */
            ok = 1;
            e.kind = P25_EVT_ENC; e.alg = (uint8_t)((w[51] << 2) | (w[52] >> 4)); e.kid = (uint16_t)(((w[52] & 15) << 12) | (w[53] << 6) | w[54]);
            if (e.alg == 0) e.alg = 0x80;
            emit(rx, &e);
        }
    }
    if (second) { if (ok) rx->st.ess_ok++; else rx->st.ess_bad++; }
    else { if (ok) rx->st.lc_ok++; else rx->st.lc_bad++; }
    deliver_voice(rx, fr);
}

static unsigned frame_dibits(int duid)
{
    switch (duid) {
    case 0x0: return 396;                              /* HDU */
    case 0x5: case 0xA: return 864;                    /* LDU1 / LDU2 */
    case 0x7: return 24 + 33 + 3 * 100 + 8;           /* TSDU: up to 3 blocks (the last block flag ends it) */
    case 0x3: return 24 + 33 + 2;                      /* TDU */
    case 0xF: return 24 + 33 + 36 + 4;                 /* TDULC */
    default:  return 24 + 33;                          /* PDU: not decoded */
    }
}

static void decode_nid(p25_rx_t *rx, const pend_t *it)
{
    uint8_t nid[64];
    unsigned k = 0;
    for (unsigned f = 24; f < 24 + 33 && k < 64; ++f) {
        if (f % 36 == 35) continue;                    /* status symbol */
        const uint8_t d = fdib(rx, it, f);
        nid[k++] = (uint8_t)(d >> 1); nid[k++] = (uint8_t)(d & 1);
    }
    int nac = 0, duid = 0;
    const int n = p25_bch_nid_decode(nid, &nac, &duid);
    /* all-zero / all-one NIDs are valid BCH words too: a stuck or silent slicer produces them, so they do not count */
    if (n < 0 || !DUID_OK[duid] || (nac == 0 && duid == 0) || (nac == 0xFFF && duid == 0xF)) { rx->st.nid_bad++; return; }
    rx->st.nid_ok++; if (n) rx->st.nid_fixed++;
    rx->st.duid[duid]++;
    rx->last_ms = now_ms(rx); rx->have_frame = 1;
    if (nac != rx->nac) { rx->nac = nac; p25_evt_t e; memset(&e, 0, sizeof e); e.kind = P25_EVT_NAC; emit(rx, &e); }
    const unsigned len = frame_dibits(duid);
    if (duid == 0x3 || duid == 0xF) { p25_evt_t e; memset(&e, 0, sizeof e); e.kind = P25_EVT_END; e.opcode = (uint8_t)duid; emit(rx, &e); return; }
    if (duid == 0x0 || duid == 0xC) return;            /* HDU / PDU: counted */
    for (int i = 0; i < 6; ++i) if (!rx->pend[i].used) {
        pend_t *q = &rx->pend[i];
        *q = *it; q->kind = PK_FRAME; q->duid = (uint8_t)duid; q->nac = (uint16_t)nac; q->need = it->S - 24u + len;
        q->used = 1;
        return;
    }
}

static void decode_frame(p25_rx_t *rx, const pend_t *it)
{
    uint8_t fr[864];
    const unsigned len = frame_dibits(it->duid);
    for (unsigned i = 0; i < len && i < sizeof fr; ++i) fr[i] = fdib(rx, it, i);
    if (it->duid == 0x5) { rx->st.ldu++; decode_ldu(rx, fr, 0); }
    else if (it->duid == 0xA) { rx->st.ldu++; decode_ldu(rx, fr, 1); }
    else if (it->duid == 0x7) decode_tsdu(rx, fr, len);
}

static void tick48(p25_rx_t *rx, float v)
{
    const uint32_t n = rx->n48++;
    const int p = (int)(n % NPH);
    ph_t *h = &rx->ph[p];
    h->mu += (v - h->mu) * ALPHA;
    const float s = v - h->mu, a = fabsf(s);
    h->am += (a - h->am) * ALPHA;
    const float t = h->am;
    const uint8_t d = s > 0 ? (s > t ? 1 : 0) : (s < -t ? 3 : 2);
    h->sh = ((h->sh << 2) | d) & MASK48;
    h->ring[h->cnt & (RING - 1)] = d;
    h->cnt++;
    if (h->cnt >= 24) {
        for (int pol = 0; pol < 2; ++pol) {
            const uint64_t x = h->sh ^ FRAME_SYNC ^ (pol ? 0xAAAAAAAAAAAAull : 0);
            const int dist = __builtin_popcountll(x);
            if (dist > SYNC_TOL) continue;
            cand_t *c = &rx->cand;
            if (!c->active) { memset(c, 0, sizeof *c); c->active = 1; c->d = 99; }
            c->last_n = n;
            if (dist < c->d) { c->d = (uint8_t)dist; c->p = (uint8_t)p; c->pol = (uint8_t)pol; c->best_cnt = h->cnt; }
        }
    }
    if (rx->cand.active && n - rx->cand.last_n > 11u) {
        cand_t *c = &rx->cand;
        rx->st.sync++;
        for (int i = 0; i < 6; ++i) if (!rx->pend[i].used) {
            pend_t *q = &rx->pend[i];
            memset(q, 0, sizeof *q);
            q->used = 1; q->kind = PK_NID; q->p = c->p; q->pol = c->pol; q->S = c->best_cnt; q->need = c->best_cnt + 33u;
            break;
        }
        c->active = 0;
    }
    for (int i = 0; i < 6; ++i) {
        pend_t *q = &rx->pend[i];
        if (!q->used || q->p != p || (int32_t)(h->cnt - q->need) < 0) continue;
        pend_t it = *q;
        q->used = 0;
        if (it.kind == PK_NID) decode_nid(rx, &it); else decode_frame(rx, &it);
    }
}

/* ---------------------------------------------------------------- front end (same as dmr_rx.c) */
static void design(float *h, int n, float fc, float fs)
{
    const int mid = n / 2; double sum = 0;
    for (int i = 0; i < n; ++i) {
        const double x = i - mid;
        const double s = x == 0 ? 2 * fc / fs : sin(2 * M_PI * fc / fs * x) / (M_PI * x);
        const double w = 0.54 - 0.46 * cos(2 * M_PI * i / (n - 1));
        h[i] = (float)(s * w); sum += h[i];
    }
    for (int i = 0; i < n; ++i) h[i] = (float)(h[i] / sum);
}

#define AFC_MAX 7000.0f
static void afc_set(p25_rx_t *rx, float hz)
{
    if (hz > AFC_MAX) hz = AFC_MAX;
    if (hz < -AFC_MAX) hz = -AFC_MAX;
    rx->afc_hz = hz;
    const double w = -2.0 * M_PI * (double)hz / 32000.0;
    rx->nco_dc = (float)cos(w); rx->nco_ds = (float)sin(w);
    if (rx->nco_c == 0 && rx->nco_s == 0) { rx->nco_c = 1; rx->nco_s = 0; }
}

void p25_rx_reset(p25_rx_t *rx)
{
    memset(rx->ch_i, 0, sizeof rx->ch_i); memset(rx->ch_q, 0, sizeof rx->ch_q);
    memset(rx->po_d, 0, sizeof rx->po_d);
    rx->pi = rx->pq = rx->yprev = 0; rx->have_prev = 0; rx->t3 = 0; rx->m = 0;
    rx->afc_sum = 0; rx->afc_n = 0; rx->afc_idle = 0; rx->afc_k = 0; rx->afc_ok0 = rx->st.nid_ok;
    rx->afc_once = 0; rx->afc_good_hz = 0;
    afc_set(rx, 0);
    memset(rx->ph, 0, sizeof rx->ph); memset(&rx->cand, 0, sizeof rx->cand); memset(rx->pend, 0, sizeof rx->pend);
    rx->nac = -1; rx->have_frame = 0;
}

void p25_rx_forget_channels(p25_rx_t *rx) { memset(rx->iden, 0, sizeof rx->iden); }

p25_rx_t *p25_rx_create(float fs_hz, p25_cb_t cb, void *user)
{
    (void)fs_hz;
    gf_init();
    p25_rx_t *rx = calloc(1, sizeof *rx);
    if (!rx) return NULL;
    rx->cb = cb; rx->user = user;
    design(rx->ch_h, CH_TAPS, 4200.f, 32000.f);
    design(rx->po_h, PO_TAPS, 2400.f, 32000.f);
    rx->nco_c = 1;
    p25_rx_reset(rx);
    return rx;
}
void p25_rx_destroy(p25_rx_t *rx) { free(rx); }

void p25_rx_process(p25_rx_t *rx, const int16_t *iq, size_t n)
{
    for (size_t k = 0; k < n; ++k) {
        rx->st.samples++;
        {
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
        const float dre = fi * rx->pi + fq * rx->pq, dim = fq * rx->pi - fi * rx->pq;
        rx->pi = fi; rx->pq = fq;
        const float d = (dre == 0 && dim == 0) ? 0 : atan2f(dim, dre);
        rx->afc_sum += d;
        if (++rx->afc_n >= 8192u) {                    /* every 256 ms */
            const uint32_t okn = rx->st.nid_ok - rx->afc_ok0;
            rx->afc_ok0 = rx->st.nid_ok;
            if (okn >= 3u) {
                const float off = (float)(rx->afc_sum / rx->afc_n * (32000.0 / (2.0 * M_PI)));
                afc_set(rx, rx->afc_hz + 0.6f * off);
                rx->afc_good_hz = rx->afc_hz; rx->afc_idle = 0; rx->afc_once = 1;
            } else if (++rx->afc_idle >= (rx->afc_once ? 4u * 20u : 4u * 3u)) {
                static const float sweep[] = { 0.f, 2500.f, -2500.f, 5000.f, -5000.f, 7000.f, -7000.f };
                rx->afc_k = (rx->afc_k + 1) % 7;
                afc_set(rx, rx->afc_good_hz + sweep[rx->afc_k]);
                rx->afc_idle = rx->afc_once ? 4u * 20u - 4u : 8u;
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
        const uint32_t m = rx->m++;
        if (rx->have_prev) {
            while (rx->t3 <= 3u * m) {
                const float fr = (float)((int32_t)(rx->t3 - 3u * (m - 1u))) * (1.0f / 3.0f);
                tick48(rx, rx->yprev + (y - rx->yprev) * fr);
                rx->t3 += 2u;
            }
        } else rx->t3 = 3u * m;
        rx->yprev = y; rx->have_prev = 1;
        if (rx->m >= (1u << 24)) { rx->m -= 1u << 24; rx->t3 -= 3u << 24; }
    }
}

void p25_rx_set_voice_cb(p25_rx_t *rx, p25_voice_cb_t cb, void *user) { rx->vcb = cb; rx->vuser = user; }
void p25_rx_get_stats(const p25_rx_t *rx, p25_stats_t *st) { *st = rx->st; }
void p25_rx_set_afc(p25_rx_t *rx, int hz) { afc_set(rx, (float)hz); rx->afc_good_hz = rx->afc_hz; }
int p25_rx_nac(const p25_rx_t *rx) { return rx->nac; }
int p25_rx_afc_hz(const p25_rx_t *rx) { return (int)rx->afc_hz; }
uint32_t p25_rx_ms_since_frame(const p25_rx_t *rx) { return rx->have_frame ? now_ms(rx) - rx->last_ms : 0xFFFFFFFFu; }
