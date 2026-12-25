/* battery.c — see battery.h. */
#include "battery.h"

/* Straight line between the empty and full voltages chosen for this radio: 3.40 V = 0 %, 4.25 V = 100 %.
 * (The Li-ion open-circuit curve put 3.80 V at 40 % and the low-battery warning came early.) */
#define V_EMPTY_MV 3400u
#define V_FULL_MV  4250u

int batt_pct_from_mv(uint32_t mv)
{
    if (mv <= V_EMPTY_MV) return 0;
    if (mv >= V_FULL_MV) return 100;
    return (int)(((mv - V_EMPTY_MV) * 100u + (V_FULL_MV - V_EMPTY_MV) / 2u) / (V_FULL_MV - V_EMPTY_MV));
}

uint32_t batt_avg_push(batt_avg_t *a, uint32_t mv)
{
    if (a->n++ == 0) a->mv = (float)mv;
    else a->mv += 0.25f * ((float)mv - a->mv);
    return (uint32_t)(a->mv + 0.5f);
}
