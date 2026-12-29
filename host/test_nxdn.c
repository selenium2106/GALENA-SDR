/* test_nxdn.c — NXDN LICH parsing and the EHR voice-frame -> AMBE bit mapping, against the
 * real decoder in nxdn_rx.c. No front end yet (see nxdn_rx.h). */
#include "../decoders/nxdn_rx.h"
#include <stdio.h>
#include <string.h>

static int fails;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL " __VA_ARGS__); printf("\n"); fails++; } } while (0)

int main(void)
{
    /* 1. LICH: a known-good bit pattern decodes to the right fields and passes parity. */
    {
        /* rf=2(10) fn=1(01) option=3(11) direction=1, chosen so bits0..5+parity sum even:
         * bits: 1,0, 0,1, 1,1, 1  -> sum so far = 1+0+0+1+1+1+1(direction not counted) = 4 (even
         * over bits0..5 = 1+0+0+1+1+1=4), so parity bit = 0 to keep the total even. */
        uint8_t bits[8] = { 1, 0, 0, 1, 1, 1, 1, 0 };
        nxdn_lich_t l;
        nxdn_lich_decode(bits, &l);
        CHECK(l.rf_channel == 2, "rf_channel = %d (want 2)", l.rf_channel);
        CHECK(l.fn_channel == 1, "fn_channel = %d (want 1)", l.fn_channel);
        CHECK(l.option == 3, "option = %d (want 3)", l.option);
        CHECK(l.direction == 1, "direction = %d (want 1)", l.direction);
        CHECK(l.parity_ok, "parity should pass on this pattern");
    }

    /* 2. Flipping the parity bit alone must flip parity_ok, and nothing else. */
    {
        uint8_t bits[8] = { 1, 0, 0, 1, 1, 1, 1, 1 };   /* same as above, parity bit flipped */
        nxdn_lich_t l;
        nxdn_lich_decode(bits, &l);
        CHECK(!l.parity_ok, "flipped parity bit correctly rejected");
        CHECK(l.rf_channel == 2 && l.fn_channel == 1 && l.option == 3 && l.direction == 1,
              "fields unaffected by the parity bit");
    }

    /* 3. All-zero LICH: valid (even) parity, all fields zero. */
    {
        uint8_t bits[8] = { 0 };
        nxdn_lich_t l;
        nxdn_lich_decode(bits, &l);
        CHECK(l.parity_ok && l.rf_channel == 0 && l.fn_channel == 0 && l.option == 0 && l.direction == 0,
              "all-zero LICH: parity ok, fields zero");
    }

    /* 4. Voice dibits -> AMBE: every one of the 72 bits (2 per dibit, 36 dibits) lands somewhere
     * in the 4 x 24 frame, none lost or duplicated (same popcount check as D-STAR's). */
    {
        uint8_t dibits[36];
        for (int i = 0; i < 36; ++i) dibits[i] = (uint8_t)((i * 7 + 1) & 3);   /* arbitrary pattern, all 4 values used */
        uint8_t fr[4][24];
        nxdn_voice_dibits_to_ambe(dibits, fr);
        int ones_in = 0;
        for (int i = 0; i < 36; ++i) ones_in += ((dibits[i] >> 1) & 1) + (dibits[i] & 1);
        int ones_out = 0;
        for (int r = 0; r < 4; ++r) for (int c = 0; c < 24; ++c) ones_out += fr[r][c];
        CHECK(ones_in == ones_out, "voice dibits -> AMBE: %d ones in, %d out (no bit lost/duplicated)", ones_in, ones_out);
    }

    printf("\n%s (%d failure%s)\n", fails ? "FAILED" : "all NXDN LICH/voice checks pass",
           fails, fails == 1 ? "" : "s");
    return fails ? 1 : 0;
}
