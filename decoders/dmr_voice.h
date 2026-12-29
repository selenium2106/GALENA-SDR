/* dmr_voice.h — DMR voice: AMBE+2 frames (from dmr_rx) -> 8 kHz speech -> 16 kHz audio for the codec.
 *
 * The vocoder is mbelib (ISC licence, third-party notice in NOTICE.md); the AMBE+2 codec itself may be covered by patents in some
 * countries (see NOTICE.md): this is for listening to your own / permitted traffic. Only ONE slot is played at a time. */
#ifndef DMR_VOICE_H
#define DMR_VOICE_H
#include <stdint.h>
#include <stddef.h>

typedef struct dmr_voice dmr_voice_t;

enum { DMRV_OFF = 0, DMRV_AUTO, DMRV_SLOT1, DMRV_SLOT2 };      /* settings.dmr_voice */

dmr_voice_t *dmr_voice_create(void);
void  dmr_voice_destroy(dmr_voice_t *v);
void  dmr_voice_set_mode(dmr_voice_t *v, int mode);                 /* DMRV_* */
void  dmr_voice_set_muted(dmr_voice_t *v, int slot, int muted);     /* encrypted call: do not play it */
void  dmr_voice_reset(dmr_voice_t *v);
/* callback for dmr_rx_set_voice_cb: user = dmr_voice_t* */
void  dmr_voice_frame(const uint8_t fr[4][24], int slot, void *user);
/* P25: one IMBE frame (8 x 23 bits, as p25_rx hands it over); NULL = lost frame. user = dmr_voice_t*. The same jitter buffer and output as DMR
 * (a voice object is used for one of the two, not both). */
void  dmr_voice_frame_imbe(const uint8_t fr[8][23], void *user);
/* D-STAR: one AMBE frame (4 x 24 bits) every 20 ms, one at a time. NULL = lost frame. user = dmr_voice_t*
 * (shares the same jitter buffer and output as DMR/P25 — one mode active at a time). */
void  dmr_voice_frame_dstar(const uint8_t fr[4][24], void *user);
/* 16 kHz mono audio for the output (-1..1); writes n samples (silence when there is no voice). Safe to call from the audio ISR
 * while dmr_voice_frame runs in the main loop (single producer / single consumer). Returns 1 while a call is being played. */
int   dmr_voice_pull(dmr_voice_t *v, float *out, size_t n);
/* statistics */
uint32_t dmr_voice_frames(const dmr_voice_t *v);       /* frames decoded */
uint32_t dmr_voice_errors(const dmr_voice_t *v);       /* total corrected bit errors (errs2) */
uint32_t dmr_voice_concealed(const dmr_voice_t *v);   /* lost frames concealed */
uint32_t dmr_voice_dry(const dmr_voice_t *v);     /* times the audio ring ran empty during a call (audible hole) */
uint32_t dmr_voice_drops(const dmr_voice_t *v);   /* frames dropped because the ring was full */
uint32_t dmr_voice_extra_ms(const dmr_voice_t *v);/* adaptive extra prefill in ms */
uint32_t dmr_voice_gaps(const dmr_voice_t *v);   /* audible gaps: lost-frame runs followed by good voice */
int      dmr_voice_slot(const dmr_voice_t *v);         /* slot being played (0 = none) */
#endif
