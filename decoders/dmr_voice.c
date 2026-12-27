/* dmr_voice.c — see dmr_voice.h */
#include "dmr_voice.h"
#include "mbelib.h"
#include <stdlib.h>
#include <string.h>
#include <math.h>

#define RING 4096u                 /* 16 kHz samples = 256 ms; power of two */
#define PREFILL 1024u              /* start playing at 64 ms: the 3 frames of a burst arrive together every 60 ms */
#define GAIN 0.7f                  /* output level: speech peaks stay below full scale (the host test measures it) */

struct dmr_voice {
    mbe_parms cur, prev, prev_enh;
    float ring[RING];
    volatile uint32_t w, r;
    int mode;
    uint8_t muted[3];
    int slot;                      /* slot locked on (1/2) or 0 */
    volatile uint32_t idle;        /* 16 kHz samples pulled since the last voice frame on the locked slot */
    int playing;                   /* ISR side: prefill reached */
    float last;                    /* last 8 kHz sample (for the 2x interpolation) */
    uint32_t frames, errs;
};

static void vreset(dmr_voice_t *v)
{
    mbe_initMbeParms(&v->cur, &v->prev, &v->prev_enh);
    v->last = 0;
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
void dmr_voice_reset(dmr_voice_t *v) { if (v) { v->slot = 0; v->idle = 0; v->muted[1] = v->muted[2] = 0; vreset(v); } }
uint32_t dmr_voice_frames(const dmr_voice_t *v) { return v ? v->frames : 0; }
uint32_t dmr_voice_errors(const dmr_voice_t *v) { return v ? v->errs : 0; }
int dmr_voice_slot(const dmr_voice_t *v) { return v ? v->slot : 0; }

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

    char f[4][24], d[49], es[64];
    for (int i = 0; i < 4; ++i) for (int j = 0; j < 24; ++j) f[i][j] = (char)fr[i][j];
    float pcm[160];
    int e1 = 0, e2 = 0;
    mbe_processAmbe3600x2450Framef(pcm, &e1, &e2, es, f, d, &v->cur, &v->prev, &v->prev_enh, 3);
    v->frames++; v->errs += (uint32_t)e2;

    /* 8 kHz -> 16 kHz (linear interpolation), into the ring; drop the frame if the consumer fell behind a whole ring */
    uint32_t w = v->w;
    if (w - v->r > RING - 400u) return;
    for (int i = 0; i < 160; ++i) {
        float x = pcm[i] * (GAIN / 32768.0f * 7.0f);
        { const float ax = fabsf(x); if (ax > 0.7f) x = copysignf(0.7f + 0.3f * tanhf((ax - 0.7f) * (1.0f / 0.3f)), x); }   /* soft limiter: no hard clipping */
        v->ring[w++ & (RING - 1u)] = 0.5f * (v->last + x);
        v->ring[w++ & (RING - 1u)] = x;
        v->last = x;
    }
    v->w = w;
}

int dmr_voice_pull(dmr_voice_t *v, float *out, size_t n)
{
    if (!v) { memset(out, 0, n * sizeof *out); return 0; }
    uint32_t avail = v->w - v->r;
    if (!v->playing && avail >= PREFILL) v->playing = 1;
    if (v->playing && avail == 0) v->playing = 0;                   /* ran dry: wait for the next prefill */
    size_t i = 0;
    if (v->playing) {
        uint32_t r = v->r;
        for (; i < n && r != v->w; ++i) out[i] = v->ring[r++ & (RING - 1u)];
        v->r = r;
    }
    for (; i < n; ++i) out[i] = 0.0f;
    v->idle += (uint32_t)n;
    return v->playing;
}
