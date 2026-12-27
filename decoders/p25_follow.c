/* p25_follow.c — see p25_follow.h. GPLv3. */
#include "p25_follow.h"
#include <string.h>

#define VOICE_FIRST_MS 3000u        /* after tuning: time to hear the first LDU (call setup sends an HDU first) */
#define VOICE_HANG_MS  2000u        /* without an LDU for this long the call is over */
#define BLACK_MS       300000u
#define PEND_MS        1500u        /* a grant is acted on if it is not older than this when the tick comes */

void p25_follow_init(p25_follow_t *f, int mode, uint32_t cc_hz)
{
    memset(f, 0, sizeof *f);
    f->mode = (uint8_t)mode; f->cc_hz = cc_hz;
}

static int blacklisted(const p25_follow_t *f, uint32_t tg, uint32_t now)
{
    for (unsigned i = 0; i < 16; ++i) if (f->black[i].until && f->black[i].tg == tg && (int32_t)(f->black[i].until - now) > 0) return 1;
    return 0;
}
static void blacklist(p25_follow_t *f, uint32_t tg, uint32_t now)
{
    unsigned i = f->black_n++ % 16u;
    f->black[i].tg = tg; f->black[i].until = now + BLACK_MS ? now + BLACK_MS : 1u;
}

void p25_follow_event(p25_follow_t *f, const p25_evt_t *e, uint32_t now)
{
    if (!f->mode) return;
    if (f->state == 0) {
        if (e->kind != P25_EVT_GRANT || !e->freq_hz || !e->group) return;
        if (e->freq_hz == f->cc_hz) return;
        if (blacklisted(f, e->dst, now)) return;
        if (f->mode == P25F_CLEAR && (e->svc & 0x40)) return;       /* the grant says encrypted */
        f->pend_hz = e->freq_hz; f->pend_tg = e->dst; f->pend_ms = now ? now : 1u;
        return;
    }
    if (e->kind == P25_EVT_ENC && e->alg != 0x80 && f->mode == P25F_CLEAR) { blacklist(f, f->tg, now); f->want_back = 1; }
    if (e->kind == P25_EVT_CALL && (e->svc & 0x40) && f->mode == P25F_CLEAR) { blacklist(f, f->tg, now); f->want_back = 1; }
}

uint32_t p25_follow_tick(p25_follow_t *f, uint32_t now, uint32_t ldu)
{
    if (!f->mode) { if (f->state) { f->state = 0; return f->cc_hz; } return 0; }
    if (f->state == 0) {
        if (!f->pend_hz) return 0;
        const int fresh = (int32_t)(now - f->pend_ms) < (int32_t)PEND_MS;
        const uint32_t hz = f->pend_hz, tg = f->pend_tg;
        f->pend_hz = 0;
        if (!fresh) return 0;
        f->state = 1; f->voice_hz = hz; f->tg = tg; f->t_enter = now; f->t_ldu = now; f->ldu_seen = ldu; f->want_back = 0; f->calls++;
        return hz;
    }
    if (ldu != f->ldu_seen) { f->ldu_seen = ldu; f->t_ldu = now; f->t_enter = 0; }
    const uint32_t lim = f->t_enter ? VOICE_FIRST_MS : VOICE_HANG_MS;
    if (f->want_back || now - f->t_ldu > lim) { f->state = 0; f->pend_hz = 0; return f->cc_hz; }
    return 0;
}
