/* battery.h — single-cell Li-ion state of charge from its voltage.
 * A voltage gauge: it does not depend on the cell's capacity (2000 or 2600 mAh read
 * the same), only on the two end voltages. */
#ifndef BATTERY_H
#define BATTERY_H
#include <stdint.h>

/* 0..100 % from the cell voltage in mV: a straight line, 3.40 V = 0 % and 4.25 V = 100 %. */
int batt_pct_from_mv(uint32_t mv);

/* Smoothing of the 5 s readings: the audio load makes the voltage move by tens of
 * mV. A first reading starts the average; later ones move it by 1/4. */
typedef struct { float mv; int n; } batt_avg_t;
uint32_t batt_avg_push(batt_avg_t *a, uint32_t mv);
#endif
