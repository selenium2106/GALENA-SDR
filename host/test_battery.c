/* test_battery.c — Li-ion voltage gauge (app/battery.c). */
#include "battery.h"
#include <stdio.h>

int main(void)
{
    int fails = 0;
    static const struct { uint32_t mv; int want; } C[] = {
        { 3000, 0 }, { 3400, 0 }, { 3530, 15 }, { 3600, 24 }, { 3800, 47 }, { 3825, 50 },
        { 4000, 71 }, { 4100, 82 }, { 4200, 94 }, { 4250, 100 }, { 4300, 100 },
    };
    for (unsigned i = 0; i < sizeof C / sizeof C[0]; ++i) {
        int p = batt_pct_from_mv(C[i].mv);
        int ok = p >= C[i].want - 1 && p <= C[i].want + 1;
        printf("%s %4lu mV -> %3d %% (expect %d)\n", ok ? "OK  " : "FAIL", (unsigned long)C[i].mv, p, C[i].want);
        fails += !ok;
    }
    /* never goes down as the voltage goes up */
    int prev = -1, mono = 1;
    for (uint32_t mv = 3000; mv <= 4400; ++mv) { int p = batt_pct_from_mv(mv); if (p < prev) mono = 0; prev = p; }
    printf("%s monotonic 3.0..4.4 V\n", mono ? "OK  " : "FAIL");
    fails += !mono;
    /* smoothing: first value as is, then 1/4 steps; a 60 mV audio dip moves it 15 mV */
    batt_avg_t a = {0};
    uint32_t v0 = batt_avg_push(&a, 3900), v1 = batt_avg_push(&a, 3840);
    int sm = v0 == 3900 && v1 == 3885;
    printf("%s smoothing: %lu then %lu mV (expect 3900, 3885)\n", sm ? "OK  " : "FAIL", (unsigned long)v0, (unsigned long)v1);
    fails += !sm;
    printf(fails ? "battery: %d FAILED\n" : "battery: OK\n", fails);
    return fails != 0;
}
