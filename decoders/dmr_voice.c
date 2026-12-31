/* dmr_voice.c — see dmr_voice.h */
#include "dmr_voice.h"
#include "mbelib.h"
#include <stdlib.h>
#include <string.h>
#include <math.h>

#define RING 16384u                /* 16 kHz samples (int16) = 1024 ms; power of two */
/* The 3 frames of a burst arrive together every 60 ms, and the main loop (display, USB, the vocoder itself) can be busy for tens of ms:
 * start playing with 150 ms in hand, and after running dry wait for 100 ms again. Costs 150 ms of delay, which is fine for listening. */
#define PREFILL 2400u
#define REFILL  1600u
#define P25_PREFILL 4000u         /* P25: an LDU brings 180 ms at once, every 180 ms */
#define P25_REFILL  3200u
/* overflow guard margin (push_pcm): how far the producer may run ahead of the consumer before a frame is dropped instead of
 * queued. DMR's bursts are small (3 frames = 960 samples) so a thin margin is enough; a P25 LDU lands all 9 frames (2880
 * samples) at once, so P25 needs enough headroom left under RING for a whole LDU to arrive without tripping the guard. */
#define DROP_MARGIN 400u
#define P25_DROP_MARGIN 3200u
#define GAIN 0.7f                  /* output level: speech peaks stay below full scale (the host test measures it) */
/* Vocoder AGC: different talkers/repeaters feed mbelib very different encoded levels (mic gain,
 * repeater audio chain), so the synthesized speech amplitude swings a lot call to call -- without
 * this, one call is near-silent and the next is uncomfortably loud, since this path skips the
 * normal audio_proc AGC entirely (see on_dmr_voice/push to aout in main.c). This tracks the block
 * peak and normalizes it toward AGC_TARGET: fast attack (clamp a sudden loud talker within ~1-2
 * blocks = 20-40 ms) and slow release (so a pause before the next word doesn't pump the gain up
 * audibly). The existing soft limiter below still catches any residual peak. */
#define AGC_TARGET   0.5f          /* in the same x units as the soft limiter's 0.7 knee: headroom under it */
#define AGC_ATTACK   0.5f          /* fraction of the way to the new (lower) gain per 20 ms block */
#define AGC_RELEASE  0.02f         /* fraction of the way to the new (higher) gain per 20 ms block */
#define AGC_GAIN_MIN 0.4f
#define AGC_GAIN_MAX 3.0f

struct dmr_voice {
    mbe_parms cur, prev, prev_enh;
    int16_t ring[RING];
    volatile uint32_t w, r;
    int mode;
    uint8_t muted[3];
    int slot;                      /* slot locked on (1/2) or 0 */
    volatile uint32_t idle;        /* 16 kHz samples pulled since the last voice frame on the locked slot */
    int playing;                   /* ISR side: prefill reached */
    int primed;                    /* a call is in progress: refill with less after an underrun */
    float last;                    /* last 8 kHz sample (for the 2x interpolation) */
    float agc_gain;                 /* vocoder AGC: current multiplier, reset to neutral at the start of each call */
    uint32_t frames, errs, concealed, gaps;   /* gaps: runs of lost frames that were followed by good voice (the audible ones) */
    int lost;                      /* lost frames in a row */
    volatile uint32_t dry, drops;  /* ring ran dry during a call (audible hole) / frames dropped because the ring was full */
    volatile uint32_t dry_pend, since_dry;   /* ring emptied and we wait to see whether voice resumes (an underrun) or the call simply ended */
    volatile uint32_t extra;       /* adaptive jitter buffer: extra samples of prefill, +40 ms per dry event (max 200 ms) */
    int p25;                       /* fed by IMBE frames (P25): frames come 9 at a time every 180 ms, so the buffer starts with more */
};

static void vreset(dmr_voice_t *v)
{
    mbe_initMbeParms(&v->cur, &v->prev, &v->prev_enh);
    v->last = 0;
    v->agc_gain = 1.0f;             /* neutral: the fast attack corrects within a couple of blocks anyway */
}

dmr_voice_t *dmr_voice_create(void)
{
    dmr_voice_t *v = (dmr_voice_t *)calloc(1, sizeof *v);
    if (!v) return NULL;
    v->mode = DMRV_AUTO;
    vreset(v);
    return v;
}

void dmr_voice_destroy(dmr_voice_t *v) { free(v); }
void dmr_voice_set_mode(dmr_voice_t *v, int mode) { if (v) { v->mode = mode; v->slot = 0; } }
void dmr_voice_set_muted(dmr_voice_t *v, int slot, int muted) { if (v && slot >= 1 && slot <= 2) v->muted[slot] = (uint8_t)muted; }
void dmr_voice_reset(dmr_voice_t *v) { if (v) { v->slot = 0; v->idle = 0; v->extra = 0; v->muted[1] = v->muted[2] = 0; vreset(v); } }
uint32_t dmr_voice_frames(const dmr_voice_t *v) { return v ? v->frames : 0; }
uint32_t dmr_voice_errors(const dmr_voice_t *v) { return v ? v->errs : 0; }
uint32_t dmr_voice_concealed(const dmr_voice_t *v) { return v ? v->concealed : 0; }
uint32_t dmr_voice_gaps(const dmr_voice_t *v) { return v ? v->gaps : 0; }
uint32_t dmr_voice_dry(const dmr_voice_t *v) { return v ? v->dry : 0; }
uint32_t dmr_voice_drops(const dmr_voice_t *v) { return v ? v->drops : 0; }
uint32_t dmr_voice_extra_ms(const dmr_voice_t *v) { return v ? v->extra / 16u : 0; }
int dmr_voice_slot(const dmr_voice_t *v) { return v ? v->slot : 0; }

static void push_pcm(dmr_voice_t *v, const float *pcm)
{
    if (v->dry_pend) {
        v->dry_pend = 0;
        if (v->since_dry < 4000u) { v->dry++; if (v->extra < 3200u) v->extra += 640u; }     /* voice came back within 0.25 s: the buffer had run dry */
    }
    /* 8 kHz -> 16 kHz (linear interpolation), into the ring; drop the frame if the consumer fell behind a whole ring */
    uint32_t w = v->w;
    const uint32_t margin = v->p25 ? P25_DROP_MARGIN : DROP_MARGIN;
    if (w - v->r > RING - margin) { v->drops++; return; }                  /* the consumer is far behind: drop the frame, do not wrap */
    /* AGC: one gain update per 160-sample (20 ms) block, from this block's peak -- cheap and
     * enough to track talker-to-talker level changes without pumping within a single word. */
    float blk_peak = 0.0f;
    for (int i = 0; i < 160; ++i) {
        float ax = fabsf(pcm[i] * (GAIN / 32768.0f * 7.0f));
        if (ax > blk_peak) blk_peak = ax;
    }
    if (blk_peak > 1e-4f) {
        float desired = AGC_TARGET / blk_peak;
        if (desired < AGC_GAIN_MIN) desired = AGC_GAIN_MIN;
        else if (desired > AGC_GAIN_MAX) desired = AGC_GAIN_MAX;
        float k = desired < v->agc_gain ? AGC_ATTACK : AGC_RELEASE;
        v->agc_gain += (desired - v->agc_gain) * k;
    }
    for (int i = 0; i < 160; ++i) {
        float x = pcm[i] * (GAIN / 32768.0f * 7.0f) * v->agc_gain;
        { const float ax = fabsf(x); if (ax > 0.7f) x = copysignf(0.7f + 0.3f * tanhf((ax - 0.7f) * (1.0f / 0.3f)), x); }   /* soft limiter: no hard clipping */
        v->ring[w++ & (RING - 1u)] = (int16_t)(16383.0f * (v->last + x));      /* 0.5 * (last + x) * 32767 */
        v->ring[w++ & (RING - 1u)] = (int16_t)(32767.0f * x);
        v->last = x;
    }
    v->w = w;
}



void dmr_voice_frame(const uint8_t fr[4][24], int slot, void *user)
{
    dmr_voice_t *v = (dmr_voice_t *)user;
    if (!v || v->mode == DMRV_OFF) return;
    if (slot < 1 || slot > 2) return;
    if (v->mode == DMRV_SLOT1 && slot != 1) return;
    if (v->mode == DMRV_SLOT2 && slot != 2) return;
    if (v->slot && slot != v->slot && v->idle > 12800u) v->slot = 0;   /* the locked slot has been silent 0.8 s: follow the other */
    if (v->slot == 0) { v->slot = slot; vreset(v); }               /* AUTO: lock on the first slot heard */
    if (slot != v->slot) return;
    v->idle = 0;
    if (v->muted[slot]) return;

    float pcm[160];
    if (!fr) {
        /* lost frame: repeat the last parameters (3 times at most, as mbelib does for a bad frame), then silence */
        if (++v->lost <= 3 && v->frames) {
            mbe_useLastMbeParms(&v->cur, &v->prev);
            mbe_moveMbeParms(&v->cur, &v->prev);
            mbe_spectralAmpEnhance(&v->cur);
            mbe_synthesizeSpeechf(pcm, &v->cur, &v->prev_enh, 3);
            mbe_moveMbeParms(&v->cur, &v->prev_enh);
        } else {
            mbe_synthesizeSilencef(pcm);
            if (v->lost == 4) mbe_initMbeParms(&v->cur, &v->prev, &v->prev_enh);
        }
        v->concealed++;
    } else {
        char f[4][24], d[49], es[64];
        for (int i = 0; i < 4; ++i) for (int j = 0; j < 24; ++j) f[i][j] = (char)fr[i][j];
        int e1 = 0, e2 = 0;
        mbe_processAmbe3600x2450Framef(pcm, &e1, &e2, es, f, d, &v->cur, &v->prev, &v->prev_enh, 3);
        if (v->lost && v->lost < 20) v->gaps++;   /* 24 lost frames at the end of a talk burst are not a gap */
        v->frames++; v->errs += (uint32_t)e2; v->lost = 0;
    }

    push_pcm(v, pcm);
}

void dmr_voice_frame_imbe(const uint8_t fr[8][23], void *user)
{
    dmr_voice_t *v = (dmr_voice_t *)user;
    if (!v || v->mode == DMRV_OFF) return;
    if (!v->p25) { v->p25 = 1; v->slot = 0; vreset(v); }
    if (v->slot == 0) { v->slot = 1; vreset(v); }
    v->idle = 0;
    if (v->muted[1]) return;
    float pcm[160];
    if (!fr) {
        if (++v->lost <= 3 && v->frames) {
            mbe_useLastMbeParms(&v->cur, &v->prev);
            mbe_moveMbeParms(&v->cur, &v->prev);
            mbe_spectralAmpEnhance(&v->cur);
            mbe_synthesizeSpeechf(pcm, &v->cur, &v->prev_enh, 3);
            mbe_moveMbeParms(&v->cur, &v->prev_enh);
        } else {
            mbe_synthesizeSilencef(pcm);
            if (v->lost == 4) mbe_initMbeParms(&v->cur, &v->prev, &v->prev_enh);
        }
        v->concealed++;
    } else {
        char f[8][23], d[88], es[64];
        for (int i = 0; i < 8; ++i) for (int k = 0; k < 23; ++k) f[i][k] = (char)fr[i][k];
        int e1 = 0, e2 = 0;
        mbe_processImbe7200x4400Framef(pcm, &e1, &e2, es, f, d, &v->cur, &v->prev, &v->prev_enh, 3);
        if (v->lost && v->lost < 20) v->gaps++;   /* 24 lost frames at the end of a talk burst are not a gap */
        v->frames++; v->errs += (uint32_t)e2; v->lost = 0;
    }
    push_pcm(v, pcm);
}

/* D-STAR: one AMBE frame (4 x 24 bits, dstar_rx's own bit order — see dstar_rx.h) every 20 ms,
 * one at a time (no burst like DMR's 3-at-once or P25's 9-at-once), so the plain DMR prefill is
 * already generous for it. NULL = lost frame. user = dmr_voice_t* (one voice object per mode, as
 * for P25 above). */
void dmr_voice_frame_dstar(const uint8_t fr[4][24], void *user)
{
    dmr_voice_t *v = (dmr_voice_t *)user;
    if (!v || v->mode == DMRV_OFF) return;
    if (v->slot == 0) { v->slot = 1; vreset(v); }
    v->idle = 0;
    if (v->muted[1]) return;
    float pcm[160];
    if (!fr) {
        if (++v->lost <= 3 && v->frames) {
            mbe_useLastMbeParms(&v->cur, &v->prev);
            mbe_moveMbeParms(&v->cur, &v->prev);
            mbe_spectralAmpEnhance(&v->cur);
            mbe_synthesizeSpeechf(pcm, &v->cur, &v->prev_enh, 3);
            mbe_moveMbeParms(&v->cur, &v->prev_enh);
        } else {
            mbe_synthesizeSilencef(pcm);
            if (v->lost == 4) mbe_initMbeParms(&v->cur, &v->prev, &v->prev_enh);
        }
        v->concealed++;
    } else {
        char f[4][24], d[49], es[64];
        for (int i = 0; i < 4; ++i) for (int j = 0; j < 24; ++j) f[i][j] = (char)fr[i][j];
        int e1 = 0, e2 = 0;
        mbe_processAmbe3600x2400Framef(pcm, &e1, &e2, es, f, d, &v->cur, &v->prev, &v->prev_enh, 3);
        if (v->lost && v->lost < 20) v->gaps++;
        v->frames++; v->errs += (uint32_t)e2; v->lost = 0;
    }
    push_pcm(v, pcm);
}

int dmr_voice_pull(dmr_voice_t *v, float *out, size_t n)
{
    if (!v) { memset(out, 0, n * sizeof *out); return 0; }
    uint32_t avail = v->w - v->r;
    const uint32_t pre = (v->p25 ? P25_PREFILL : PREFILL) + v->extra, refill = (v->p25 ? P25_REFILL : REFILL) + v->extra / 2u;
    if (!v->playing && avail >= (v->primed ? refill : pre)) { v->playing = 1; v->primed = 1; }
    if (v->playing && avail == 0) { v->playing = 0; v->dry_pend = 1; v->since_dry = 0; }   /* counted when voice resumes soon: at the end of a call it is normal */                  /* ran dry: wait for the next prefill */
    size_t i = 0;
    if (v->playing) {
        uint32_t r = v->r;
        for (; i < n && r != v->w; ++i) out[i] = (float)v->ring[r++ & (RING - 1u)] * (1.0f / 32768.0f);
        v->r = r;
    }
    for (; i < n; ++i) out[i] = 0.0f;
    v->idle += (uint32_t)n;
    if (v->dry_pend && !v->playing) v->since_dry += (uint32_t)n;
    if (!v->playing && v->idle > 8000u) v->primed = 0;           /* 0.5 s of silence: the next call starts with the full prefill */
    return v->playing;
}
