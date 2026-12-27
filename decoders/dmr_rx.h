/* dmr_rx.h — DMR (ETSI TS 102 361-1) call-information decoder, main-loop side. No voice audio.
 *
 * Input: complex int16 baseband at 32 kHz (dsp/sonde_iq.c: the dial frequency at 0 Hz, passband +-10 kHz),
 * the same input as pocsag_rx. Chain:
 *   channel low-pass (33 taps, -6 dB at 4.2 kHz) -> FM discriminator -> low-pass (2.4 kHz)
 *   -> linear interpolation to 48 kHz = 10 samples per symbol (4800 baud)
 *   -> ten slicers, one per sampling phase, each with its own DC and level estimate:
 *      dibit +3 = 01, +1 = 00, -1 = 10, -3 = 11; threshold between the inner and the outer levels = mean |s|
 *   -> sync search on every phase (48 bits, <= 5 bit errors, both polarities): BS / MS, voice / data
 *   -> the phase with the fewest errors is kept and the 264-bit burst around the sync is decoded:
 *        data bursts : SLOT TYPE (Golay 20,8) = colour code + data type; BPTC(196,96) for
 *                      voice LC header / terminator LC (RS 12,9 checked) and CSBK (CRC-CCITT checked)
 *        voice bursts: the superframe is followed (frames B..F, 288 dibits apart): EMB (QR 16,7) gives the
 *                      colour code, and the four embedded-LC fragments give the caller (checksum checked)
 *        base-station frames: CACH (TACT, Hamming 7,4) gives the time slot.
 * A call is reported only from an LC that passed its check (RS 12,9 or the 5-bit checksum), so false syncs on
 * noise do not produce IDs.
 *
 * Not done: voice (AMBE+2 is patented), data blocks, encryption keys, trunking. Direct-mode (MS) bursts have no
 * CACH: their slot is shown as 0.
 *
 * Format references: ETSI TS 102 361-1 (air interface), dmr_utils3 (N0MJS, GPLv3) for the code tables.
 * Portable C11. GPLv3.
 */
#ifndef DMR_RX_H
#define DMR_RX_H

#include <stdint.h>
#include <stddef.h>

enum {
    DMR_EVT_VOICE_LC = 0,   /* voice LC header, or the embedded LC of a voice superframe: a call with source / destination */
    DMR_EVT_TERMINATOR,     /* terminator with LC: the call ended */
    DMR_EVT_CSBK,           /* control signalling block (opcode, FID) */
    DMR_EVT_DATA,           /* data header / PI header / data blocks (type only) */
    DMR_EVT_SYNC            /* first sync of a transmission, or the colour code changed (no IDs yet) */
};

typedef struct {
    uint8_t  kind;          /* DMR_EVT_* */
    uint8_t  bs;            /* 1 = base-station (repeater) framing with CACH, 0 = direct mode */
    uint8_t  slot;          /* 1 or 2 from the CACH, 0 = unknown */
    uint8_t  cc;            /* colour code 0..15, 255 = not known yet */
    uint8_t  data_type;     /* slot type 0..11 for data bursts, 255 for voice */
    uint8_t  embedded;      /* 1 = the LC came from the voice superframe, 0 = from a header / terminator burst */
    uint8_t  flco;          /* full-LC opcode: 0 group voice, 3 unit-to-unit voice; CSBK: opcode (6 bits) */
    uint8_t  fid;           /* feature set id (0 = standard) */
    uint8_t  group;         /* 1 = destination is a talk group, 0 = a single radio */
    uint8_t  emergency;     /* service options: emergency bit */
    uint8_t  encrypted;     /* service options: privacy bit */
    uint32_t src;           /* source radio ID (24 bits) */
    uint32_t dst;           /* destination ID (24 bits) */
    uint8_t  crc_ok;        /* the LC / CSBK check passed (1 for every reported voice LC) */
} dmr_evt_t;

typedef void (*dmr_cb_t)(const dmr_evt_t *e, void *user);

typedef struct dmr_rx dmr_rx_t;

/* One 72-bit AMBE+2 voice frame (20 ms), de-interleaved into the 4 x 24 layout the vocoder wants (ambe_fr[row][col]), and its slot (1, 2 or
 * 0 = unknown). fr == NULL: a frame was lost (conceal it). The voice itself is not decoded here: see dmr_voice.h. */
typedef void (*dmr_voice_cb_t)(const uint8_t fr[4][24], int slot, void *user);
void dmr_rx_set_voice_cb(dmr_rx_t *rx, dmr_voice_cb_t cb, void *user);

typedef struct {
    uint32_t sync_bs_data, sync_bs_voice, sync_ms_data, sync_ms_voice;   /* sync words found (candidates, before checks) */
    uint32_t bursts_ok;          /* data bursts whose slot type passed Golay */
    uint32_t bursts_bad;         /* data sync found but the slot type did not decode */
    uint32_t lc_ok, lc_bad;      /* LC blocks (header / terminator / embedded) that passed / failed the check */
    uint32_t csbk_ok, csbk_bad;
    uint32_t dt[16];             /* data bursts by data type */
    uint32_t lc_rs_fixed;        /* LCs saved by the Reed-Solomon one-byte correction */
    uint32_t voice_chains;       /* voice syncs that started a chain */
    uint32_t voice_calls;        /* chains confirmed by the EMB of the next burst */
    uint32_t voice_frames;       /* AMBE+2 frames handed to the voice callback */
    uint32_t emb_ok;             /* voice-frame EMB fields that decoded */
    uint32_t calls;              /* VOICE_LC events */
    uint32_t samples;
} dmr_stats_t;

/* fs_hz: input rate, 32000 (SONDE_IQ_FS_OUT). Returns NULL if out of memory. The callback runs inside dmr_rx_process(). */
dmr_rx_t *dmr_rx_create(float fs_hz, dmr_cb_t cb, void *user);
void   dmr_rx_destroy(dmr_rx_t *rx);
void   dmr_rx_reset(dmr_rx_t *rx);                 /* restart acquisition (after a retune) */
size_t dmr_rx_state_size(void);
/* n complex samples, interleaved re,im int16 (any n). */
void   dmr_rx_process(dmr_rx_t *rx, const int16_t *iq, size_t n);
void   dmr_rx_get_stats(const dmr_rx_t *rx, dmr_stats_t *st);
/* Colour code of the channel (last good slot type / EMB), 255 if unknown; and the time since the last sync in ms. */
int    dmr_rx_colour_code(const dmr_rx_t *rx);
uint32_t dmr_rx_ms_since_sync(const dmr_rx_t *rx);
/* 1 if the last sync found had the inverted polarity (I/Q swapped or inverted deviation). */
int    dmr_rx_afc_hz(const dmr_rx_t *rx);       /* frequency correction applied by the AFC, Hz (the repeater is at dial + this) */
int    dmr_rx_inverted(const dmr_rx_t *rx);

/* Exposed for tests. */
int  dmr_bptc19696_decode(const uint8_t in[196], uint8_t out[12]);       /* returns bits corrected, -1 if not converged */
int  dmr_rs129_fix(uint8_t lc[12], uint8_t mask);                 /* repairs one wrong byte: 0 valid, 1 repaired, -1 no */
int  dmr_rs129_check(const uint8_t lc[12], uint8_t mask);                /* 1 if the 3 check bytes = RS parity ^ mask */
uint16_t dmr_crc_ccitt(const uint8_t *d, size_t n);
const uint32_t *dmr_test_golay(void);                                    /* the 256 slot-type codewords */
int  dmr_golay_2087_decode(uint32_t w20, int *data);                     /* returns errors (0..), -1 if > 3 */

#endif
