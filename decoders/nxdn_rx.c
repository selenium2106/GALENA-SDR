/* nxdn_rx.c — see nxdn_rx.h. Tables ported from dsdcc (F4EXB, GPLv3), verified against the
 * published source; round-trip tested in host/test_nxdn.c. */
#include "nxdn_rx.h"
#include <stdlib.h>
#include <string.h>

void nxdn_lich_decode(const uint8_t lich_bits[8], nxdn_lich_t *out)
{
    memset(out, 0, sizeof *out);
    out->rf_channel = (uint8_t)(2u * lich_bits[0] + lich_bits[1]);
    out->fn_channel = (uint8_t)(2u * lich_bits[2] + lich_bits[3]);
    out->option     = (uint8_t)(2u * lich_bits[4] + lich_bits[5]);
    out->direction  = lich_bits[6];
    int sum = lich_bits[0] + lich_bits[1] + lich_bits[2] + lich_bits[3]
            + lich_bits[4] + lich_bits[5] + lich_bits[7];   /* bits 0..5 + the parity bit itself */
    out->parity_ok = (uint8_t)((sum % 2) == 0);
}

/* dsdcc DSDNXDN::rW/rX/rY/rZ: dibit i's high bit -> ambe_fr[rW[i]][rX[i]], low bit ->
 * ambe_fr[rY[i]][rZ[i]]. */
static const uint8_t RW[36] = {
    0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1,
    0, 1, 0, 1, 0, 2, 0, 2, 0, 2, 0, 2, 0, 2, 0, 2, 0, 2,
};
static const uint8_t RX[36] = {
    23, 10, 22, 9, 21, 8, 20, 7, 19, 6, 18, 5, 17, 4, 16, 3, 15, 2,
    14, 1, 13, 0, 12, 10, 11, 9, 10, 8, 9, 7, 8, 6, 7, 5, 6, 4,
};
static const uint8_t RY[36] = {
    0, 2, 0, 2, 0, 2, 0, 2, 0, 3, 0, 3, 1, 3, 1, 3, 1, 3,
    1, 3, 1, 3, 1, 3, 1, 3, 1, 3, 1, 3, 1, 3, 1, 3, 1, 3,
};
static const uint8_t RZ[36] = {
    5, 3, 4, 2, 3, 1, 2, 0, 1, 13, 0, 12, 22, 11, 21, 10, 20, 9,
    19, 8, 18, 7, 17, 6, 16, 5, 15, 4, 14, 3, 13, 2, 12, 1, 11, 0,
};

void nxdn_voice_dibits_to_ambe(const uint8_t dibits[36], uint8_t fr[4][24])
{
    memset(fr, 0, 4 * 24);
    for (int i = 0; i < 36; ++i) {
        fr[RW[i]][RX[i]] = (uint8_t)((dibits[i] >> 1) & 1);
        fr[RY[i]][RZ[i]] = (uint8_t)(dibits[i] & 1);
    }
}

/* ---- front end: not implemented yet (see nxdn_rx.h) ---- */
struct nxdn_rx { uint32_t samples; };

nxdn_rx_t *nxdn_rx_create(float fs_hz) { (void)fs_hz; return (nxdn_rx_t *)calloc(1, sizeof(nxdn_rx_t)); }
void nxdn_rx_destroy(nxdn_rx_t *rx) { free(rx); }

void nxdn_rx_process(nxdn_rx_t *rx, const int16_t *iq, size_t n)
{
    /* TODO: 4FSK front end (reuse dmr_rx.c's filter/discriminator/resampler almost unchanged —
     * same modulation family as DMR, just a different sync word (0xCDF59, 20 bits) and frame
     * length (384 bits)), then per-frame: 8 LICH dibits -> nxdn_lich_decode(), then by
     * fn_channel either 2 x 36-dibit EHR voice sub-frames -> nxdn_voice_dibits_to_ambe() ->
     * dmr_voice_frame() (NXDN shares DMR's own AMBE+2 half-rate codec directly), or SACCH
     * (caller/TG info — its own interleave + punctured convolutional code, not ported yet).
     * Needs a real captured NXDN signal to tune against (the `iq` console recorder). */
    (void)iq;
    if (rx) rx->samples += n;
}
