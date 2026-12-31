/* touch_cal.h — touchscreen calibration: a simple per-axis scale + offset applied to the
 * FT6x36's raw coordinates before they reach the UI. Some panels (seen on at least one
 * Malahit clone) are glued slightly rotated or off-centre against the LCD, so a tap lands
 * on the wrong row/column even though the panel itself works and the protocol is correct.
 * No rotation/skew term: these are flat, single-touch capacitive panels glued straight, and
 * a 2-point (opposite-corner) calibration already fixes the observed offset/scale cases. */
#ifndef TOUCH_CAL_H
#define TOUCH_CAL_H
#include <stdint.h>
#include <stdbool.h>

typedef struct {
    int16_t sx, ox;   /* X: scale (Q8.8, 256 = 1.0x), offset (screen px) */
    int16_t sy, oy;   /* Y: scale (Q8.8, 256 = 1.0x), offset (screen px) */
} touch_cal_t;

/* identity: screen = raw, unchanged from before calibration existed */
#define TOUCH_CAL_IDENTITY ((touch_cal_t){ 256, 0, 256, 0 })

/* From two raw taps and the screen points they were meant to hit (opposite corners),
 * solves the per-axis scale/offset. Returns false (and *out left at identity) if the two
 * points don't differ enough on both axes for the result to be trustworthy, or if the
 * recovered scale is wildly off 1:1 (a bad/ghost tap, not a real calibration attempt). */
bool touch_cal_compute(touch_cal_t *out,
                        int raw_x1, int raw_y1, int scr_x1, int scr_y1,
                        int raw_x2, int raw_y2, int scr_x2, int scr_y2);

/* Maps one raw point to screen space in place, clamped to [0, scr_w-1] x [0, scr_h-1]. */
void touch_cal_apply(const touch_cal_t *c, int scr_w, int scr_h, uint16_t *x, uint16_t *y);

#endif
