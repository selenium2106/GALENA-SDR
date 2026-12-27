/* p25_follow.h — P25 trunk following with ONE tuner: stay on the control channel, and when it grants a voice channel, retune to it for the
 * call and come back afterwards. Pure logic (no hardware): the caller feeds it the decoder's events and a clock, and does the retuning.
 *
 *   control channel --GRANT (frequency known, not blacklisted, clear unless mode ALL)--> voice channel
 *   voice channel   --no LDU for 2 s / encrypted (mode CLEAR) / user tunes away--> control channel
 *
 * While on the voice channel the control channel is not heard, so grants for other talk groups are missed (a second tuner is needed for that).
 * Calls that turn out to be encrypted (LDU2 algorithm id) are left at once and the talk group is not followed again for 5 minutes (a talk group is encrypted or not, it does not change from call to call). GPLv3. */
#ifndef P25_FOLLOW_H
#define P25_FOLLOW_H
#include <stdint.h>
#include "p25_rx.h"

enum { P25F_OFF = 0, P25F_CLEAR, P25F_ALL };     /* settings.p25_follow */

typedef struct {
    uint8_t  mode, state;              /* state: 0 control channel, 1 voice channel */
    uint8_t  want_back;
    uint32_t cc_hz, voice_hz, tg;
    uint32_t pend_hz, pend_tg, pend_ms;
    uint32_t t_enter, t_ldu, ldu_seen;
    uint32_t calls;                    /* calls followed */
    struct { uint32_t tg, until; } black[16];
    uint8_t  black_n;
} p25_follow_t;

void p25_follow_init(p25_follow_t *f, int mode, uint32_t cc_hz);     /* also when the user changes the dial or the mode */
void p25_follow_event(p25_follow_t *f, const p25_evt_t *e, uint32_t now_ms);
/* Call regularly (every 100 ms or so) with the clock and the decoder's count of LDU frames so far (LDU1 + LDU2). Returns the frequency to
 * tune to now (Hz), or 0 for no change. */
uint32_t p25_follow_tick(p25_follow_t *f, uint32_t now_ms, uint32_t ldu_count);
#endif
