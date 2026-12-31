/* test_touch_cal.c — touch_cal: recovers a known synthetic offset/scale, round-trips
 * through apply(), clamps to screen bounds, and rejects degenerate calibration taps. */
#include "../drivers/touch_cal.h"
#include <stdio.h>
#include <stdlib.h>

static int g_fail;
#define CHECK(c, msg) do { if (!(c)) { printf("FAIL: %s\n", msg); g_fail++; } } while (0)

int main(void)
{
    /* 1) exact 1:1 identity-ish panel, offset by (+6,-4): raw 10,10 -> screen 16,6; raw 460,300 -> screen 466,296 */
    {
        touch_cal_t c;
        bool ok = touch_cal_compute(&c, 10, 10, 16, 6, 460, 300, 466, 296);
        CHECK(ok, "compute: well-separated offset-only points should succeed");
        CHECK(c.sx == 256 && c.sy == 256, "compute: 1:1 scale recovered as identity (256)");
        uint16_t x = 10, y = 10;
        touch_cal_apply(&c, 480, 320, &x, &y);
        CHECK(x == 16 && y == 6, "apply: raw point 1 maps back to its screen target");
        x = 460; y = 300;
        touch_cal_apply(&c, 480, 320, &x, &y);
        CHECK(x == 466 && y == 296, "apply: raw point 2 maps back to its screen target");
    }
    /* 2) a panel that over-reports by 10% in X, under-reports by 5% in Y, with an offset */
    {
        touch_cal_t c;
        /* raw range 480 wide should map to a 480-wide screen range -> sx ~= 256/1.10 = 232 */
        bool ok = touch_cal_compute(&c, 0, 0, 0, 0, 440, 504, 480, 480);
        CHECK(ok, "compute: scaled panel should succeed");
        uint16_t x = 220, y = 252;   /* the raw midpoint of the two calibration points */
        touch_cal_apply(&c, 480, 320, &x, &y);
        CHECK(x >= 238 && x <= 242, "apply: X scale (10% over-report) corrected near the midpoint");
        CHECK(y >= 238 && y <= 242, "apply: Y scale (5% under-report) corrected near the midpoint");
    }
    /* 3) clamping: a point mapping outside the screen is clamped, not wrapped or left negative */
    {
        touch_cal_t c = TOUCH_CAL_IDENTITY;
        uint16_t x = 0, y = 0;
        c.ox = -50; c.oy = -50;    /* raw 0,0 -> screen -50,-50 before clamping */
        touch_cal_apply(&c, 480, 320, &x, &y);
        CHECK(x == 0 && y == 0, "apply: a point mapping below 0 is clamped to 0");
        x = 478; y = 318;
        c.ox = 50; c.oy = 50;      /* raw max -> screen max + 50, past the edge */
        touch_cal_apply(&c, 480, 320, &x, &y);
        CHECK(x == 479 && y == 319, "apply: a point mapping past the edge is clamped to it");
    }
    /* 4) degenerate taps: two points too close together (a double-tap on roughly the same
     * spot, not a real two-corner calibration) must be rejected, leaving identity */
    {
        touch_cal_t c;
        bool ok = touch_cal_compute(&c, 100, 100, 100, 100, 105, 103, 440, 280);
        CHECK(!ok, "compute: a near-duplicate raw tap (too little spread) is rejected");
        CHECK(c.sx == 256 && c.ox == 0 && c.sy == 256 && c.oy == 0, "compute: rejection leaves *out at identity");
    }
    /* 5) a wild scale (e.g. a ghost touch on one axis) is rejected rather than trusted */
    {
        touch_cal_t c;
        bool ok = touch_cal_compute(&c, 0, 0, 0, 0, 100, 300, 480, 280);
        CHECK(!ok, "compute: an implausible (>2x) recovered scale is rejected");
    }
    printf(g_fail ? "test_touch_cal: %d FAILED\n" : "test_touch_cal: all passed\n", g_fail);
    return g_fail ? 1 : 0;
}
