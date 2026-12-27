/* test_dmr.c — DMR decoder: self tests (no argument) and decoding of a 32 kHz int16 I/Q file (argument). */
#include "../decoders/dmr_rx.h"
#include "../decoders/dmr_voice.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static double g_t;
static void cb(const dmr_evt_t *e, void *u)
{
    (void)u;
    static const char *K[] = { "VOICE", "TERM", "CSBK", "DATA", "SYNC" };
    printf("%8.2f s  %-5s %s slot %u CC %u", g_t, K[e->kind], e->bs ? "BS" : "MS", e->slot, e->cc);
    if (e->kind == DMR_EVT_VOICE_LC || e->kind == DMR_EVT_TERMINATOR)
        printf("  %s %u -> %s%u  flco %u fid %u%s%s%s", e->embedded ? "emb" : "hdr", (unsigned)e->src, e->group ? "TG " : "ID ", (unsigned)e->dst,
               e->flco, e->fid, e->emergency ? " EMERG" : "", e->encrypted ? " ENC" : "", "");
    if (e->kind == DMR_EVT_CSBK) printf("  op 0x%02x fid 0x%02x dst %u src %u", e->flco, e->fid, (unsigned)e->dst, (unsigned)e->src);
    printf("\n");
}


/* ---- self tests -------------------------------------------------------------------------------------------------
 * Vectors made with an independent encoder (dmr_utils3, N0MJS): the LC 00 10 00 00 C3 50 00 07 F7
 * (group call, FID 0x10, TG 50000, source 2039) as a voice LC header and as a terminator LC, BPTC(196,96) coded. */
static const char *HDR_HEX  = "01b703b4102048d0ef20f08164904f046e01ae5330a4510b50";
static const char *TERM_HEX = "01d80360109048a8ef50f02175d07c8418016a53b0a5c10860";
static const uint8_t LC9[9] = { 0x00, 0x10, 0x00, 0x00, 0xC3, 0x50, 0x00, 0x07, 0xF7 };
static const uint8_t PAR_H[3] = { 0x9c, 0x4a, 0x23 }, PAR_T[3] = { 0x93, 0x45, 0x2c };

static int g_fail;
#define CHECK(c, msg) do { if (!(c)) { printf("FAIL: %s\n", msg); g_fail++; } } while (0)

static void hex_to_bits(const char *hex, uint8_t *bits, int n)
{
    for (int i = 0; i < n; ++i) {
        int c = hex[i / 4]; int v = c <= '9' ? c - '0' : c - 'a' + 10;
        bits[i] = (uint8_t)((v >> (3 - i % 4)) & 1);
    }
}

static void test_fec(void)
{
    uint8_t bits[196], out[12], lc[12];
    memcpy(lc, LC9, 9);
    hex_to_bits(HDR_HEX, bits, 196);
    CHECK(dmr_bptc19696_decode(bits, out) == 0, "BPTC header: clean decode");
    CHECK(memcmp(out, LC9, 9) == 0 && memcmp(out + 9, PAR_H, 3) == 0, "BPTC header: LC and check bytes");
    CHECK(dmr_rs129_check(out, 0x96), "RS(12,9) header mask");
    CHECK(!dmr_rs129_check(out, 0x99), "RS(12,9): the terminator mask must not match a header");
    hex_to_bits(TERM_HEX, bits, 196);
    CHECK(dmr_bptc19696_decode(bits, out) == 0 && memcmp(out, LC9, 9) == 0 && memcmp(out + 9, PAR_T, 3) == 0, "BPTC terminator");
    CHECK(dmr_rs129_check(out, 0x99), "RS(12,9) terminator mask");
    /* one wrong byte anywhere in the 12 is repaired, two are not (they must not be "repaired" into something else) */
    {
        int fixed_all = 1;
        uint8_t good[12]; memcpy(good, LC9, 9); memcpy(good + 9, PAR_H, 3);
        for (int i = 0; i < 12; ++i)
            for (int e = 1; e < 256; e += 37) {
                uint8_t w[12]; memcpy(w, good, 12); w[i] ^= (uint8_t)e;
                if (dmr_rs129_fix(w, 0x96) != 1 || memcmp(w, good, 12) != 0) fixed_all = 0;
            }
        CHECK(fixed_all, "RS(12,9): one wrong byte (any position) is repaired");
        uint8_t w[12]; memcpy(w, good, 12);
        CHECK(dmr_rs129_fix(w, 0x96) == 0, "RS(12,9): a valid word is left alone");
        int wrong = 0;
        for (int i = 0; i < 12; ++i)
            for (int j = i + 1; j < 12; ++j) {
                memcpy(w, good, 12); w[i] ^= 0x55; w[j] ^= 0xA3;
                if (dmr_rs129_fix(w, 0x96) >= 0 && memcmp(w, good, 12) == 0) wrong++;     /* "fixed" back to the original from two errors: impossible */
            }
        CHECK(wrong == 0, "RS(12,9): two wrong bytes are not turned into the original");
    }
    /* 1 and 2 bit errors (different rows / columns) are repaired */
    hex_to_bits(HDR_HEX, bits, 196);
    bits[17] ^= 1;
    CHECK(dmr_bptc19696_decode(bits, out) >= 1 && memcmp(out, LC9, 9) == 0, "BPTC: 1 bit error");
    bits[90] ^= 1; bits[150] ^= 1;
    CHECK(dmr_bptc19696_decode(bits, out) >= 1 && memcmp(out, LC9, 9) == 0, "BPTC: 3 bit errors");
    /* Golay(20,8): all 256 codewords decode, errors up to 2 bits are corrected, the code distance is 6 or more */
    int dmin = 99;
    for (int a = 0; a < 256; ++a) {
        int d; uint32_t w = dmr_test_golay()[a];
        CHECK(dmr_golay_2087_decode(w, &d) == 0 && d == a, "Golay: clean");
        CHECK(dmr_golay_2087_decode(w ^ 0x00401u, &d) == 2 && d == a, "Golay: 2 errors");
        for (int b = a + 1; b < 256; ++b) { int x = __builtin_popcount(w ^ dmr_test_golay()[b]); if (x < dmin) dmin = x; }
    }
    CHECK(dmin >= 6, "Golay: minimum distance");
}

/* ---- synthetic transmitter: BS data bursts, 4FSK (+-648 / +-1944 Hz), 32 kHz complex baseband ---------------------- */
static uint64_t g_rng = 88172645463325252ull;
static double rnd(void) { g_rng ^= g_rng << 13; g_rng ^= g_rng >> 7; g_rng ^= g_rng << 17; return (double)(g_rng >> 11) / 9007199254740992.0; }
static double gauss(void) { double u = rnd() + 1e-12, v = rnd(); return sqrt(-2 * log(u)) * cos(2 * M_PI * v); }

static int g_ndib;
static uint8_t g_dib[12000];
static void put_bits(const uint8_t *b, int n) { for (int i = 0; i + 1 < n; i += 2) g_dib[g_ndib++] = (uint8_t)(b[i] << 1 | b[i + 1]); }
static void put_sync(uint64_t w) { for (int i = 23; i >= 0; --i) g_dib[g_ndib++] = (uint8_t)((w >> (2 * i)) & 3); }

/* one 144-dibit base-station frame: CACH (TACT: AT = 1, TC, LCSS = 0), 98 info bits, slot type, sync, slot type, 98 info bits */
static void put_frame(int tc, int cc, int dt, const uint8_t *info196)
{
    uint8_t cach[24] = { 0 };
    static const uint8_t pos[7] = { 0, 4, 8, 12, 14, 18, 22 };
    unsigned at = 1, t = (unsigned)tc, l1 = 0, l0 = 0;
    unsigned tact = (at << 6 | t << 5 | l1 << 4 | l0 << 3) | (at ^ t ^ l1) << 2 | (t ^ l1 ^ l0) << 1 | (at ^ t ^ l0);
    for (int i = 0; i < 7; ++i) cach[pos[i]] = (uint8_t)((tact >> (6 - i)) & 1);
    put_bits(cach, 24);
    uint32_t st = dmr_test_golay()[cc << 4 | dt];
    uint8_t b[10];
    put_bits(info196, 98);
    for (int i = 0; i < 10; ++i) b[i] = (uint8_t)((st >> (19 - i)) & 1);
    put_bits(b, 10);
    put_sync(0xDFF57D75DF5Dull);                            /* BS data */
    for (int i = 0; i < 10; ++i) b[i] = (uint8_t)((st >> (9 - i)) & 1);
    put_bits(b, 10);
    put_bits(info196 + 98, 98);
}

static struct { int voice, term, slot2, src_ok, dst_ok, cc; } g_seen;
static void tcb(const dmr_evt_t *e, void *u)
{
    (void)u;
    if (e->kind == DMR_EVT_VOICE_LC) { g_seen.voice++; if (e->slot == 2) g_seen.slot2++; g_seen.src_ok += e->src == 2039; g_seen.dst_ok += e->dst == 50000 && e->group; }
    if (e->kind == DMR_EVT_TERMINATOR) g_seen.term++;
    g_seen.cc = e->cc;
}

static void run_synth(double snr_db, double off_hz, int *voice, int *term)
{
    uint8_t hdr[196], term_b[196], idle[196];
    hex_to_bits(HDR_HEX, hdr, 196); hex_to_bits(TERM_HEX, term_b, 196);
    for (int i = 0; i < 196; ++i) idle[i] = (uint8_t)(rnd() < 0.5);          /* real bursts are random-looking: a long run of one symbol would pull the level estimate */
    g_ndib = 0; g_rng = 88172645463325252ull;
    for (int i = 0; i < 12; ++i) g_dib[g_ndib++] = (uint8_t)(rnd() * 4);      /* some leading symbols */
    int tc = 0;
    for (int f = 0; f < 60; ++f) {                          /* slot 2 carries the call, slot 1 idles; header, idle..., terminator */
        const int slot2 = tc == 1;
        if (slot2 && f == 5) put_frame(tc, 8, 1, hdr);
        else if (slot2 && f == 57) put_frame(tc, 8, 2, term_b);
        else put_frame(tc, 8, 9, idle);
        tc ^= 1;
    }
    memset(&g_seen, 0, sizeof g_seen);
    dmr_rx_t *rx = dmr_rx_create(32000.f, tcb, NULL);
    static int16_t iq[2 * 512]; int ni = 0;
    double ph = 0, y = 0, sps = 32000.0 / 4800.0, sig = 8000.0;
    int nsamp = (int)(g_ndib * sps) + 3200;
    /* noise: complex AWGN over the 32 kHz bandwidth, the signal power is sig^2 */
    double nsd = sig / pow(10.0, snr_db / 20.0) * sqrt(32000.0 / 7200.0) / sqrt(2.0);
    for (int n = 0; n < nsamp; ++n) {
        /* cosine interpolation between the symbol values: exact at the symbol centres, no inter-symbol interference there */
        double pos = n / sps; int k = (int)pos; double fr = pos - k;
        double l0 = k < g_ndib ? ((g_dib[k] == 1) ? 3 : (g_dib[k] == 0) ? 1 : (g_dib[k] == 2) ? -1 : -3) : 0;
        double l1 = k + 1 < g_ndib ? ((g_dib[k + 1] == 1) ? 3 : (g_dib[k + 1] == 0) ? 1 : (g_dib[k + 1] == 2) ? -1 : -3) : 0;
        y = (l0 + (l1 - l0) * (1.0 - cos(M_PI * fr)) / 2.0) * 648.0;
        ph += 2 * M_PI * (y + off_hz) / 32000.0;
        iq[2 * ni] = (int16_t)(sig * cos(ph) + nsd * gauss()); iq[2 * ni + 1] = (int16_t)(sig * sin(ph) + nsd * gauss());
        if (++ni == 512) { dmr_rx_process(rx, iq, 512); ni = 0; }
    }
    dmr_rx_process(rx, iq, (size_t)ni);
    if (getenv("DMR_DBG")) { dmr_stats_t st; dmr_rx_get_stats(rx, &st); printf("  dbg: sync BSd %u BSv %u, bursts ok %u bad %u, lc ok %u bad %u cc %d\n", st.sync_bs_data, st.sync_bs_voice, st.bursts_ok, st.bursts_bad, st.lc_ok, st.lc_bad, dmr_rx_colour_code(rx)); }
    *voice = g_seen.voice; *term = g_seen.term;
    dmr_rx_destroy(rx);
}

static void test_synth(void)
{
    int v, t;
    run_synth(30, 0, &v, &t);
    CHECK(v == 1 && t == 1, "synthetic call, clean: one header, one terminator");
    CHECK(g_seen.src_ok == 1 && g_seen.dst_ok == 1, "synthetic call: source 2039, group 50000");
    CHECK(g_seen.slot2 == 1, "synthetic call: slot 2 from the CACH");
    CHECK(g_seen.cc == 8, "synthetic call: colour code 8");
    run_synth(30, 900, &v, &t);
    CHECK(v == 1, "synthetic call with a 900 Hz carrier offset");
    run_synth(30, -1400, &v, &t);
    CHECK(v == 1, "synthetic call with a -1400 Hz carrier offset");
    run_synth(14, 300, &v, &t);
    CHECK(v >= 1, "synthetic call at 14 dB SNR (7.2 kHz band)");
}

static int run_tests(void)
{
    test_fec();
    test_synth();
    printf(g_fail ? "test_dmr: %d FAILED\n" : "test_dmr: all passed\n", g_fail);
    return g_fail != 0;
}

int main(int argc, char **argv)
{
    if (argc < 2) return run_tests();
    FILE *f = fopen(argv[1], "rb");
    if (!f) { perror(argv[1]); return 1; }
    double t0 = argc > 2 ? atof(argv[2]) : 0, t1 = argc > 3 ? atof(argv[3]) : 1e9;
    fseek(f, (long)(t0 * 32000) * 4, SEEK_SET);
    dmr_rx_t *rx = dmr_rx_create(32000.f, cb, NULL);
    /* DMR_WAV=out.raw: decode the voice (slot per DMR_SLOT=0 auto,1,2) to 16 kHz int16 mono, then print the level */
    const char *wav = getenv("DMR_WAV");
    dmr_voice_t *vc = NULL; FILE *wf = NULL;
    if (wav) {
        vc = dmr_voice_create(); wf = fopen(wav, "wb");
        const char *sl = getenv("DMR_SLOT");
        dmr_voice_set_mode(vc, sl ? DMRV_AUTO + atoi(sl) : DMRV_AUTO);
        dmr_rx_set_voice_cb(rx, dmr_voice_frame, vc);
    }
    static int16_t buf[1024];
    size_t n; double t = t0;
    while (t < t1 && (n = fread(buf, 4, 256, f)) > 0) {
        g_t = t;
        dmr_rx_process(rx, buf, n);
        t += n / 32000.0;
        if (vc) {   /* the radio's ISR pulls 16 kHz audio in step with the I/Q */
            static float a[400]; size_t m = (size_t)(n / 2);
            dmr_voice_pull(vc, a, m);
            static int16_t o[400];
            for (size_t i = 0; i < m; ++i) { float x = a[i] * 32767.f; o[i] = x > 32767 ? 32767 : x < -32767 ? -32767 : (int16_t)x; }
            fwrite(o, 2, m, wf);
        }
    }
    dmr_stats_t st; dmr_rx_get_stats(rx, &st);
    printf("sync BSdata %u BSvoice %u MSdata %u MSvoice %u | bursts ok %u bad %u | LC ok %u bad %u | CSBK ok %u bad %u | EMB ok %u | calls %u | CC %d%s\n",
           st.sync_bs_data, st.sync_bs_voice, st.sync_ms_data, st.sync_ms_voice, st.bursts_ok, st.bursts_bad, st.lc_ok, st.lc_bad,
           st.csbk_ok, st.csbk_bad, st.emb_ok, st.calls, dmr_rx_colour_code(rx), dmr_rx_inverted(rx) ? " (inverted)" : "");
    printf("data types:"); for (int i = 0; i < 16; ++i) if (st.dt[i]) printf(" %d:%u", i, st.dt[i]); printf("\n");
    if (vc) { printf("voice: %u frames, %u bit errors\n", dmr_voice_frames(vc), dmr_voice_errors(vc)); fclose(wf); dmr_voice_destroy(vc); }
    dmr_rx_destroy(rx); fclose(f);
    return 0;
}
