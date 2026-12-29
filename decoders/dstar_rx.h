/* dstar_rx.h — D-STAR (DV mode) call-information + voice decoder, main-loop side.
 *
 * STATUS (this commit): the full chain is implemented — header FEC (descrambler, bit
 * interleaver, rate-1/2 K=3 Viterbi, CRC-CCITT), voice-frame -> AMBE bit mapping, AND the GMSK
 * front end (channel filter + FM discriminator + 48 kHz/10-phase resample, same design as
 * dmr_rx.c; binary slicer + sync correlator against FRAME_SYNC/DATA_SYNC/END_SYNC). Tested
 * end-to-end in host/test_dstar.c against a synthetic GMSK signal (own from-scratch modulator,
 * standard Gaussian-pulse-shaping + FM — not derived from any licensed source): sync
 * acquisition, header decode and voice-frame streaming through the real front end all check
 * out.
 *
 * KNOWN LIMITATION (found while building that test, not yet fixed): dstar_rx_process() locks
 * the symbol phase once, at FRAME_SYNC, and never re-adjusts it. With a perfectly matched
 * clock this is fine, but any small timing-rate difference between transmitter and receiver —
 * normal between two independent crystals, and present even in the synthetic test at ~1000
 * symbols in — accumulates and eventually misaligns frame boundaries, which is exactly why the
 * 24-bit DATA_SYNC marker repeats every 21st voice/data frame in the real protocol. The decoder
 * counts frames but does not yet re-sync on that marker — doing so (and, ideally, nudging the
 * locked phase by a fraction of a symbol on each hit rather than only re-arming wholesale) is
 * the next piece needed before a real, multi-second D-STAR call stays decoded all the way
 * through. A real captured signal (the console's `iq` recorder, once a radio hears D-STAR
 * traffic) is still the way to confirm sync acquisition itself against a real transmitter's
 * GMSK waveform, which the synthetic test can't fully stand in for.
 *
 * Input: complex int16 baseband at 32 kHz, same convention as dmr_rx / p25_rx (dial frequency
 * at 0 Hz). D-STAR DV is GMSK at 4800 baud (one bit per symbol — no dibit slicing like
 * DMR/NXDN's 4FSK).
 *
 * Frame layout: header (328 bits raw, rate-1/2 convolutional + interleave + scramble -> 660
 * bits) once at the start of a transmission, then repeating every 20 ms: 72 bits of AMBE voice
 * + 24 bits of slow data (which carries the 24-bit DATA_SYNC pattern every 21st frame instead
 * of user data, for mid-stream resync — see the limitation above). Vocoder: AMBE at 3600x2400
 * (2400 bps voice + 1200 bps FEC) — mbelib already has it (mbe_processAmbe3600x2400Framef,
 * shared with DMR's AMBE+2 via dmr_voice_frame_dstar()).
 *
 * Format references: the ICOM/JARL D-STAR air-interface spec is not freely published; the sync
 * words, header FEC (scrambler + interleaver + K=3 Viterbi) and CRC-CCITT tables here are
 * ported from MMDVM (Jonathan G4KLX, GPLv2-or-later, github.com/g4klx/MMDVM, DStarRX.cpp /
 * DStarDefines.h) — a mature, deployed, working D-STAR modem. The voice-frame bit-to-AMBE
 * mapping (dW/dX below) is ported from dsdcc (f4exb, GPLv3, github.com/f4exb/dsdcc, dstar.cpp)
 * — both GPL-compatible with this project. Portable C11. GPLv3.
 */
#ifndef DSTAR_RX_H
#define DSTAR_RX_H

#include <stdint.h>
#include <stddef.h>

enum {
    DSTAR_EVT_HEADER = 0,   /* a header passed its CRC: has the four callsigns */
    DSTAR_EVT_SYNC,         /* voice stream resynced (DATA_SYNC seen) without a header (joined mid-call) */
    DSTAR_EVT_END           /* END_SYNC seen: the transmission finished */
};

typedef struct {
    uint8_t kind;           /* DSTAR_EVT_* */
    uint8_t flag[3];        /* repeater/flags byte 0: bit 2 set = data (not voice); not fully decoded here */
    char    rpt2[9];        /* 8 characters + NUL, trailing spaces kept as the air interface sends them */
    char    rpt1[9];
    char    your[9];
    char    my[9];
    char    my_suffix[5];   /* 4 characters + NUL */
} dstar_evt_t;

typedef void (*dstar_cb_t)(const dstar_evt_t *e, void *user);

typedef struct dstar_rx dstar_rx_t;

/* One 72-bit AMBE frame (20 ms), already placed into the 4 x 24 layout the vocoder wants
 * (ambe_fr[row][col], via the dW/dX table) — pass straight to dmr_voice_frame_dstar(). NULL =
 * a frame was lost (conceal it). */
typedef void (*dstar_voice_cb_t)(const uint8_t fr[4][24], void *user);
void dstar_rx_set_voice_cb(dstar_rx_t *rx, dstar_voice_cb_t cb, void *user);

typedef struct {
    uint32_t header_ok, header_bad;     /* headers whose CRC passed / failed */
    uint32_t data_syncs;                 /* periodic resync markers seen */
    uint32_t voice_frames;               /* AMBE frames handed to the voice callback */
    uint32_t samples;
} dstar_stats_t;

/* fs_hz: input rate, 32000 (SONDE_IQ_FS_OUT). Returns NULL if out of memory. The callback runs
 * inside dstar_rx_process(). See the file comment above for what's tested and the known
 * frame-alignment-drift limitation on long transmissions. */
dstar_rx_t *dstar_rx_create(float fs_hz, dstar_cb_t cb, void *user);
void   dstar_rx_destroy(dstar_rx_t *rx);
void   dstar_rx_reset(dstar_rx_t *rx);
void   dstar_rx_process(dstar_rx_t *rx, const int16_t *iq, size_t n);
void   dstar_rx_get_stats(const dstar_rx_t *rx, dstar_stats_t *st);

/* Exposed for host tests (host/test_dstar.c): the header FEC chain in isolation, no front end
 * needed. dstar_header_decode: descrambles + de-interleaves + Viterbi-decodes 83 bytes (660
 * encoded bits) into 41 raw header bytes; returns 1 if the CRC-CCITT check passes, 0 otherwise.
 * dstar_header_parse: splits a CRC-good 41-byte header into the event's callsign fields. */
int  dstar_header_decode(const uint8_t enc[83], uint8_t out[41]);
void dstar_header_parse(const uint8_t hdr[41], dstar_evt_t *e);
uint16_t dstar_crc_ccitt(const uint8_t *d, size_t n);   /* D-STAR's variant (poly 0x1021, init 0xFFFF, inverted) */
/* 72 raw voice bits (MSB-first, as the air interface sends them; bit i = (bits[i/8] >> (7-i%8)) & 1)
 * -> the 4 x 24 AMBE frame layout (dW/dX table). */
void dstar_voice_bits_to_ambe(const uint8_t bits[9], uint8_t fr[4][24]);

#endif
