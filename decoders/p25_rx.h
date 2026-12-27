/* p25_rx.h — APCO P25 phase 1 (FDMA, C4FM 4800 baud, TIA-102.BAAA) receiver, main-loop side.
 *
 * Input: complex int16 baseband at 32 kHz (dsp/sonde_iq.c: the dial frequency at 0 Hz, passband +-10 kHz), the same input as dmr_rx.
 * Chain (the front end is the one of dmr_rx.c):
 *   AFC mixer -> channel low-pass -> FM discriminator -> low-pass -> 48 kHz (10 samples / symbol) -> ten slicers, one per phase
 *   -> 48-bit frame sync (<= 6 bit errors, both polarities) -> NID (64 bits: NAC 12 bits + DUID 4 bits, BCH 63,16,23 corrected up to 11 bits)
 *   -> by DUID:
 *        LDU1 : 9 IMBE voice frames + link control (Hamming 10,6,3 + Reed-Solomon 24,12,13): who talks to which group
 *        LDU2 : 9 IMBE voice frames + encryption sync (RS 24,16,9): algorithm id / key id
 *        TSDU : 1..3 trunking signalling blocks (rate 1/2 trellis, Viterbi, CRC-16): channel grants, channel table, site info
 *        TDU / TDULC : end of transmission.   HDU, PDU : counted only.
 * The voice is not decoded here: the 9 IMBE frames of every LDU go to the voice callback (p25 voice = dmr_voice.c with mbelib).
 *
 * Not done: HDU contents, data (PDU) blocks, encryption keys (never), phase 2 (TDMA), simulcast LSM / CQPSK.
 * Format references (tables only, no code copied): TIA-102.BAAA / AABB / AABC; OP25 (osmocom, GPLv3) and DSD (ISC) for the bit positions
 * and the code tables. Portable C11. GPLv3.
 */
#ifndef P25_RX_H
#define P25_RX_H

#include <stdint.h>
#include <stddef.h>

enum {
    P25_EVT_NAC = 0,   /* first frame heard, or the NAC changed (nac) */
    P25_EVT_CALL,      /* LDU1 link control: group / unit-to-unit call (src, dst, group, svc) */
    P25_EVT_ENC,       /* LDU2 encryption sync: alg, kid (alg 0x80 = clear) */
    P25_EVT_END,       /* TDU / TDULC: transmission ended */
    P25_EVT_GRANT,     /* TSBK voice channel grant (or update): dst = talk group, src, chan, freq_hz (0 = channel table not known yet) */
    P25_EVT_SITE,      /* RFSS / network status: sysid, wacn, rfss, site, chan, freq_hz of the control channel */
    P25_EVT_TSBK       /* any other TSBK: opcode, mfid (and the 8 argument bytes in arg) */
};

typedef struct {
    uint8_t  kind;          /* P25_EVT_* */
    uint8_t  opcode;        /* TSBK opcode (6 bits) / LCO for CALL */
    uint8_t  mfid;          /* manufacturer id (0 = standard) */
    uint8_t  group;         /* CALL / GRANT: dst is a talk group (1) or a unit (0) */
    uint8_t  svc;           /* service options byte: 0x80 emergency, 0x40 encrypted, 0x20 duplex, 0x10 packet, 0x08 phase 2, 0x07 priority */
    uint8_t  alg;           /* ENC: algorithm id */
    uint16_t nac;           /* network access code, 12 bits */
    uint16_t chan;          /* GRANT / SITE: 16-bit channel id (iden 4 bits + channel number 12 bits) */
    uint16_t kid;           /* ENC: key id */
    uint16_t sysid;         /* SITE: system id (12 bits) */
    uint8_t  rfss, site;    /* SITE */
    uint32_t wacn;          /* SITE (network status): 20 bits */
    uint32_t src, dst;
    uint32_t freq_hz;       /* GRANT / SITE: downlink frequency of the channel, 0 if its iden table entry has not been heard */
    uint8_t  arg[8];        /* TSBK: argument bytes */
} p25_evt_t;

typedef void (*p25_cb_t)(const p25_evt_t *e, void *user);

/* One IMBE voice frame (20 ms) in the layout mbelib wants (imbe_fr[row][col], 8 rows of 23 bits, rows 4..6 use 15, row 7 uses 7).
 * fr == NULL: the frame was lost (conceal it). */
typedef void (*p25_voice_cb_t)(const uint8_t fr[8][23], void *user);

typedef struct p25_rx p25_rx_t;

typedef struct {
    uint32_t sync;                 /* frame syncs found (candidates) */
    uint32_t nid_ok, nid_bad;      /* NIDs that passed / failed the BCH (bad = too many errors or a DUID that does not exist) */
    uint32_t nid_fixed;            /* NIDs that needed bit corrections */
    uint32_t duid[16];             /* frames by DUID (after a good NID) */
    uint32_t lc_ok, lc_bad;        /* LDU1 link control words passing / failing Reed-Solomon */
    uint32_t ess_ok, ess_bad;      /* LDU2 encryption sync */
    uint32_t tsbk_ok, tsbk_bad;    /* trunking signalling blocks passing / failing the CRC */
    uint32_t voice_frames;         /* IMBE frames handed to the voice callback */
    uint32_t grants;               /* voice grants seen */
    uint32_t ldu;                  /* LDU1 + LDU2 frames decoded (the call is on while this grows) */
    uint32_t samples;
} p25_stats_t;

p25_rx_t *p25_rx_create(float fs_hz, p25_cb_t cb, void *user);   /* fs_hz: 32000. NULL if out of memory */
void   p25_rx_destroy(p25_rx_t *rx);
void   p25_rx_reset(p25_rx_t *rx);                 /* restart acquisition (after a retune); keeps the channel table */
void   p25_rx_forget_channels(p25_rx_t *rx);       /* also clear the channel table (another system) */
void   p25_rx_set_voice_cb(p25_rx_t *rx, p25_voice_cb_t cb, void *user);
void   p25_rx_process(p25_rx_t *rx, const int16_t *iq, size_t n);
void   p25_rx_get_stats(const p25_rx_t *rx, p25_stats_t *st);
int    p25_rx_nac(const p25_rx_t *rx);             /* NAC of the last good frame, -1 if none */
int    p25_rx_afc_hz(const p25_rx_t *rx);
void   p25_rx_set_afc(p25_rx_t *rx, int hz);           /* start from this frequency correction (after a retune to a channel with a similar offset) */
uint32_t p25_rx_ms_since_frame(const p25_rx_t *rx);   /* ms since the last good NID, 0xFFFFFFFF if none */
/* Downlink frequency of a 16-bit channel id from the iden table, 0 if unknown. */
uint32_t p25_rx_channel_freq(const p25_rx_t *rx, unsigned chan);

/* Exposed for tests. */
int  p25_bch_nid_decode(const uint8_t bits[64], int *nac, int *duid);               /* errors corrected (0..11), -1 failed */
int  p25_rs_decode(uint8_t r[63], int nroots);                                       /* r[0] = highest power; corrected symbols, -1 failed */
void p25_rs_encode(uint8_t r[63], int nroots);                                       /* fills r[63-nroots..62] from r[0..62-nroots] */
int  p25_tsbk_trellis(const uint8_t bits[196], uint8_t out[12]);                    /* Viterbi on the rate-1/2 trellis; returns the path error count */
uint16_t p25_crc16(const uint8_t *d, size_t n);                                      /* TIA-102 CRC-16 over the data and its 2 CRC bytes: 0 = valid */
void p25_bch_nid_encode(int nac, int duid, uint8_t bits[64]);                        /* for tests */

#endif
