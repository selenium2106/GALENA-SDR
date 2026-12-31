/* touch_cal.c — see touch_cal.h */
#include "touch_cal.h"
#include <stdlib.h>

bool touch_cal_compute(touch_cal_t *out, int raw_x1, int raw_y1, int scr_x1, int scr_y1,
                        int raw_x2, int raw_y2, int scr_x2, int scr_y2)
{
    *out = TOUCH_CAL_IDENTITY;
    const int dxr = raw_x2 - raw_x1, dyr = raw_y2 - raw_y1;
    const int dxs = scr_x2 - scr_x1, dys = scr_y2 - scr_y1;
    /* the two taps must be well apart on both axes (opposite corners), or noise in a couple
     * of raw units would swing the scale wildly */
    if (abs(dxr) < 16 || abs(dyr) < 16) return false;
    const long sx = (dxs * 256L) / dxr;
    const long sy = (dys * 256L) / dyr;
    /* a real panel's raw-to-screen scale is close to 1:1 (it reports in roughly screen-sized
     * units already); anything past 2x either way is a bad tap, not a real offset */
    if (sx < 128 || sx > 512 || sy < 128 || sy > 512) return false;
    const long ox = scr_x1 - ((long)raw_x1 * sx) / 256;
    const long oy = scr_y1 - ((long)raw_y1 * sy) / 256;
    out->sx = (int16_t)sx; out->ox = (int16_t)ox;
    out->sy = (int16_t)sy; out->oy = (int16_t)oy;
    return true;
}

void touch_cal_apply(const touch_cal_t *c, int scr_w, int scr_h, uint16_t *x, uint16_t *y)
{
    long sxv = ((long)*x * c->sx) / 256 + c->ox;
    long syv = ((long)*y * c->sy) / 256 + c->oy;
    if (sxv < 0) sxv = 0; else if (sxv >= scr_w) sxv = scr_w - 1;
    if (syv < 0) syv = 0; else if (syv >= scr_h) syv = scr_h - 1;
    *x = (uint16_t)sxv;
    *y = (uint16_t)syv;
}
