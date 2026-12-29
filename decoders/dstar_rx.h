/* dstar_rx.h — D-STAR (DV mode) call-information + voice decoder, main-loop side.
 *
 * STATUS (this commit): the header FEC chain (descrambler, bit interleaver, rate-1/2 K=3
 * Viterbi decoder, CRC-CCITT) and the voice-frame -> AMBE bit mapping are implemented and
 * verified against a synthetic round trip (host/test_dstar.c: encode with the same tables,
 * decode, byte-for-byte match). The GMSK front end (symbol timing recovery, sync acquisition
 * from real 32 kHz baseband) is NOT implemented yet — dstar_rx_process() is a stub. That is
 * the next step; it needs either a careful port of MMDVM's sample-accurate sync correlator
 * or real captured D-STAR I/Q to test against (see docs/consola's `iq` recorder).
 *
 * Input (once the front end exists): complex int16 baseband at 32 kHz, same convention as
 * dmr_rx / p25_rx (dial frequency at 0 Hz). D-STAR DV is GMSK at 4800 baud (one bit per
 * symbol — no dibit slicing like DMR/NXDN's 4FSK).
 *
 * Frame layout: header (328 bits raw, rate-1/2 convolutional + interleave + scramble -> 660
 * bits) once at the start of a transmission, then repeating every 20 ms: 72 bits of AMBE voice
 * + 24 bits of slow data (which carries the 24-bit DATA_SYNC pattern every 21st frame instead
 * of user data, for mid-stream resync). Vocoder: AMBE at 3600x2400 (2400 bps voice + 1200 bps
 * FEC) — mbelib already has it (mbe_processAmbe3600x2400Framef, shared with DMR's AMBE+2 via
 * dmr_voice_frame_dstar()).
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
 * inside dstar_rx_process(). NOTE: process() is currently a stub (see the file comment above) —
 * the decoder does not yet find sync in real baseband. */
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
