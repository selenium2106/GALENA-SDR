/* nxdn_rx.h — NXDN (ICD) call-information + voice decoder, main-loop side.
 *
 * STATUS (this commit): the LICH (Link Information CHannel: 8 bits at the start of every 384-bit
 * frame, says what kind of frame follows) and the EHR voice-frame -> AMBE bit mapping are
 * implemented and tested (host/test_nxdn.c). The 4FSK front end (symbol timing recovery, sync
 * acquisition from real 32 kHz baseband) is NOT implemented yet — nxdn_rx_process() is a stub,
 * same as D-STAR (see dstar_rx.h) and for the same reason: it needs a real captured NXDN signal
 * to tune timing recovery against (the console's `iq` recorder, once a radio hears NXDN traffic).
 *
 * Input (once the front end exists): complex int16 baseband at 32 kHz. NXDN (the half-rate,
 * 6.25 kHz-channel variant, "NXDN48") is 4FSK at 2400 baud (dibits, same family as DMR's 4FSK —
 * the front end can reuse DMR's filter/discriminator/resampler almost unchanged, just a
 * different sync word and frame length: 20-bit FSW 0xCDF59, 384-bit frames).
 *
 * Frame layout: LICH (8 dibits, 1 bit used per dibit: dibit>>1) says the functional channel,
 * then either voice (EHR: 36 dibits = 72 bits per sub-frame, two sub-frames per 384-bit frame)
 * or signalling (SACCH, carrying caller/TG info — not implemented here yet). Vocoder: the SAME
 * AMBE+2 half-rate (2450 bps) codec as DMR — dmr_voice_frame() (DMR's own entry point) can be
 * reused directly once the front end hands over a frame, no new mbelib call needed.
 *
 * Format references: the NXDN Forum's ICD is not freely published; the sync word, frame
 * geometry and LICH layout here are ported from MMDVM (Jonathan G4KLX, GPLv2-or-later,
 * github.com/g4klx/MMDVM, NXDNDefines.h); the voice bit-to-AMBE mapping (rW/rX/rY/rZ) and the
 * LICH field layout + parity formula are ported from dsdcc (f4exb, GPLv3,
 * github.com/f4exb/dsdcc, nxdn.cpp) — both GPL-compatible with this project. Portable C11.
 * GPLv3.
 */
#ifndef NXDN_RX_H
#define NXDN_RX_H

#include <stdint.h>
#include <stddef.h>

typedef struct {
    uint8_t rf_channel;      /* should be 2 (RDCH) for a traffic channel */
    uint8_t fn_channel;      /* functional channel: what kind of frame follows */
    uint8_t option;          /* full/half rate, Tx/Rx on, stealing, depending on fn_channel */
    uint8_t direction;       /* 0 = inbound (subscriber), 1 = outbound (base station) */
    uint8_t parity_ok;       /* 1 if the even-parity check over all 8 bits passed */
} nxdn_lich_t;

/* lich_bits[8]: already the single bit each LICH dibit carries (dibit >> 1), MSB (bit 0) first,
 * as the air interface sends them — the front end extracts these, this function only parses
 * and parity-checks them. */
void nxdn_lich_decode(const uint8_t lich_bits[8], nxdn_lich_t *out);

/* 36 dibits (EHR voice sub-frame, values 0..3) -> the 4 x 24 AMBE+2 frame layout (ambe_fr), via
 * the rW/rX/rY/rZ table — pass straight to dmr_voice_frame() (DMR's own AMBE+2, same codec). */
void nxdn_voice_dibits_to_ambe(const uint8_t dibits[36], uint8_t fr[4][24]);

typedef struct nxdn_rx nxdn_rx_t;
nxdn_rx_t *nxdn_rx_create(float fs_hz);
void   nxdn_rx_destroy(nxdn_rx_t *rx);
void   nxdn_rx_process(nxdn_rx_t *rx, const int16_t *iq, size_t n);   /* stub for now */

#endif
