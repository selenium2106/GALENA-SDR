/* test_p25.c — P25 phase 1 decoder: codes (self-consistency) and, with a file argument, a real recording.
 *   ./test_p25                       code tests
 *   ./test_p25 file.s16              32 kHz complex int16 baseband, prints the events and the statistics
 *   P25_WAV=out.raw ./test_p25 file.s16   also writes the 16 kHz int16 speech (LDU voice, mbelib)
 * Build: gcc -O2 -Wall -Wextra -I../decoders -o test_p25 test_p25.c ../decoders/p25_rx.c ../decoders/dmr_voice.c ../decoders/mbelib.c \
 *        ../decoders/ambe3600x2450.c ../decoders/imbe7200x4400.c ../decoders/ecc.c -lm */
#include "p25_rx.h"
#include "dmr_voice.h"
#include "p25_follow.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int fails;
#define CHECK(c) do { if (!(c)) { printf("FAIL line %d: %s\n", __LINE__, #c); ++fails; } } while (0)

static unsigned rnd_state = 12345;
static unsigned rnd(void) { rnd_state = rnd_state * 1664525u + 1013904223u; return rnd_state >> 8; }

static void code_tests(void)
{
    /* RS over GF(64): the three P25 codes */
    static const int nr[3] = { 12, 8, 16 }, kk[3] = { 12, 16, 20 };
    for (int c = 0; c < 3; ++c) {
        int good = 0, tot = 0;
        for (int trial = 0; trial < 200; ++trial) {
            uint8_t r[63] = {0}, o[63];
            const int n = kk[c] + nr[c];
            for (int i = 63 - n; i < 63 - nr[c]; ++i) r[i] = (uint8_t)(rnd() & 63);
            p25_rs_encode(r, nr[c]); memcpy(o, r, 63);
            CHECK(p25_rs_decode(r, nr[c]) == 0);
            const int ne = (int)(rnd() % (unsigned)(nr[c] / 2 + 1));
            for (int e = 0; e < ne; ++e) { int p = 63 - n + (int)(rnd() % (unsigned)n); r[p] ^= (uint8_t)(1 + rnd() % 63); }
            int got = p25_rs_decode(r, nr[c]);
            ++tot; if (got >= 0 && memcmp(r, o, 63) == 0) ++good;
        }
        printf("RS(%d,%d): %d/%d corrected\n", nr[c] + kk[c], kk[c], good, tot);
        CHECK(good == tot);
    }
    /* BCH NID */
    int good = 0, tot = 0;
    for (int trial = 0; trial < 300; ++trial) {
        const int nac = (int)(rnd() & 0xFFF), duid = "\x05\x0A\x07\x03\x0F\x00\x0C"[rnd() % 7];
        uint8_t b[64]; p25_bch_nid_encode(nac, duid, b);
        int na, du;
        CHECK(p25_bch_nid_decode(b, &na, &du) == 0 && na == nac && du == duid);
        const int ne = (int)(rnd() % 12);
        for (int e = 0; e < ne; ++e) b[rnd() % 63] ^= 1;
        const int r = p25_bch_nid_decode(b, &na, &du);
        ++tot; if (r >= 0 && na == nac && du == duid) ++good;
    }
    printf("BCH(63,16): %d/%d NIDs with up to 11 errors\n", good, tot);
    CHECK(good >= tot - 2);
    /* CRC */
    uint8_t blk[12] = { 0x80, 0, 1, 2, 3, 4, 5, 6, 7, 8, 0, 0 };
    /* append the check by brute force: find the 16 bits that make the register valid */
    int found = 0;
    for (unsigned v = 0; v < 65536 && !found; ++v) { blk[10] = (uint8_t)(v >> 8); blk[11] = (uint8_t)v; if (p25_crc16(blk, 12) == 0) found = 1; }
    CHECK(found);
}

static void follow_tests(void)
{
    p25_follow_t f; p25_evt_t g; memset(&g, 0, sizeof g);
    p25_follow_init(&f, P25F_CLEAR, 866750000u);
    g.kind = P25_EVT_GRANT; g.group = 1; g.dst = 44521; g.freq_hz = 867250000u; g.svc = 0x04;
    uint32_t t = 1000;
    CHECK(p25_follow_tick(&f, t, 0) == 0);
    p25_follow_event(&f, &g, t);
    CHECK(p25_follow_tick(&f, t + 100, 0) == 867250000u);              /* clear grant: follow */
    CHECK(p25_follow_tick(&f, t + 200, 0) == 0);
    p25_follow_event(&f, &g, t + 300);                                  /* grants on the voice channel are ignored */
    CHECK(p25_follow_tick(&f, t + 2000, 1) == 0);                       /* an LDU arrived: the call goes on */
    CHECK(p25_follow_tick(&f, t + 3900, 1) == 0);                       /* 1.9 s without LDU: still within the hang time */
    CHECK(p25_follow_tick(&f, t + 4200, 1) == 866750000u);              /* 2.2 s: back to the control channel */
    /* encrypted grant is skipped in CLEAR, followed in ALL */
    g.svc = 0x44; t += 10000; p25_follow_event(&f, &g, t);
    CHECK(p25_follow_tick(&f, t + 50, 5) == 0);
    p25_follow_init(&f, P25F_ALL, 866750000u);
    p25_follow_event(&f, &g, t); CHECK(p25_follow_tick(&f, t + 50, 5) == 867250000u);
    /* a call found to be encrypted by the LDU2 is left at once and the talk group is not followed for 5 min */
    p25_follow_init(&f, P25F_CLEAR, 866750000u);
    g.svc = 0x04; p25_follow_event(&f, &g, t);
    CHECK(p25_follow_tick(&f, t + 50, 5) == 867250000u);
    p25_evt_t en; memset(&en, 0, sizeof en); en.kind = P25_EVT_ENC; en.alg = 0xAA;
    p25_follow_event(&f, &en, t + 500);
    CHECK(p25_follow_tick(&f, t + 600, 6) == 866750000u);
    p25_follow_event(&f, &g, t + 1000); CHECK(p25_follow_tick(&f, t + 1100, 6) == 0);
    p25_follow_event(&f, &g, t + 301000); CHECK(p25_follow_tick(&f, t + 301050, 6) == 867250000u);
    /* no LDU ever: give up after the setup time */
    p25_follow_init(&f, P25F_CLEAR, 866750000u);
    p25_follow_event(&f, &g, t); CHECK(p25_follow_tick(&f, t + 10, 0) == 867250000u);
    CHECK(p25_follow_tick(&f, t + 2900, 0) == 0);
    CHECK(p25_follow_tick(&f, t + 3100, 0) == 866750000u);
    /* a stale grant is dropped; unknown frequency is not followed */
    p25_follow_init(&f, P25F_CLEAR, 866750000u);
    p25_follow_event(&f, &g, t); CHECK(p25_follow_tick(&f, t + 5000, 0) == 0);
    g.freq_hz = 0; p25_follow_event(&f, &g, t + 6000); CHECK(p25_follow_tick(&f, t + 6010, 0) == 0);
    printf("follow logic: checked\n");
}

static p25_stats_t S;
static p25_rx_t *rx;
static dmr_voice_t *vo;
static unsigned nev;
static void on_evt(const p25_evt_t *e, void *u)
{
    (void)u;
    ++nev;
    if (nev > 60) return;
    switch (e->kind) {
    case P25_EVT_NAC: printf("NAC 0x%03x\n", e->nac); break;
    case P25_EVT_CALL: printf("CALL %s %u < %u  svc %02x\n", e->group ? "TG" : "ID", (unsigned)e->dst, (unsigned)e->src, e->svc); break;
    case P25_EVT_ENC: printf("ENC alg %02x kid %04x\n", e->alg, e->kid); break;
    case P25_EVT_END: printf("END (duid %x)\n", e->opcode); break;
    case P25_EVT_GRANT: printf("GRANT tg %u src %u chan %04x %.4f MHz op %02x\n", (unsigned)e->dst, (unsigned)e->src, e->chan, e->freq_hz / 1e6, e->opcode); break;
    case P25_EVT_SITE: printf("SITE sys %03x wacn %05x rfss %u site %u chan %04x %.4f MHz\n", e->sysid, (unsigned)e->wacn, e->rfss, e->site, e->chan, e->freq_hz / 1e6); break;
    default: printf("TSBK op %02x mfid %02x  %02x%02x%02x%02x%02x%02x%02x%02x\n", e->opcode, e->mfid, e->arg[0], e->arg[1], e->arg[2], e->arg[3], e->arg[4], e->arg[5], e->arg[6], e->arg[7]);
    }
}
static void on_voice(const uint8_t fr[8][23], void *u) { dmr_voice_frame_imbe(fr, u); }

int main(int argc, char **argv)
{
    code_tests();
    follow_tests();
    if (argc > 1) {
        FILE *f = fopen(argv[1], "rb");
        if (!f) { perror(argv[1]); return 2; }
        rx = p25_rx_create(32000.f, on_evt, NULL);
        vo = dmr_voice_create();
        const char *wav = getenv("P25_WAV");
        FILE *w = wav ? fopen(wav, "wb") : NULL;
        if (wav) p25_rx_set_voice_cb(rx, on_voice, vo);
        int16_t buf[2 * 1600];
        size_t n;
        while ((n = fread(buf, 4, 1600, f)) > 0) {
            p25_rx_process(rx, buf, n);
            if (w) { float a[800]; for (int k = 0; k < 1; ++k) { dmr_voice_pull(vo, a, 800); int16_t o[800]; for (int i = 0; i < 800; ++i) o[i] = (int16_t)(a[i] * 32767); fwrite(o, 2, 800, w); } }
        }
        p25_rx_get_stats(rx, &S);
        printf("syncs %u  NID ok %u (fixed %u) bad %u  AFC %+d Hz  NAC %d\n", S.sync, S.nid_ok, S.nid_fixed, S.nid_bad, p25_rx_afc_hz(rx), p25_rx_nac(rx));
        printf("DUID: HDU %u TDU %u LDU1 %u TSDU %u LDU2 %u PDU %u TDULC %u\n", S.duid[0], S.duid[3], S.duid[5], S.duid[7], S.duid[10], S.duid[12], S.duid[15]);
        printf("LC ok %u bad %u  ESS ok %u bad %u  TSBK ok %u bad %u  grants %u  voice frames %u\n", S.lc_ok, S.lc_bad, S.ess_ok, S.ess_bad, S.tsbk_ok, S.tsbk_bad, S.grants, S.voice_frames);
        if (w) { printf("voice: %u frames, %u bit errors, %u concealed\n", dmr_voice_frames(vo), dmr_voice_errors(vo), dmr_voice_concealed(vo)); fclose(w); }
        fclose(f);
    }
    printf(fails ? "FAILED\n" : "all passed\n");
    return fails != 0;
}
