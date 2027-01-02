/* spectrum.h — 160 kHz panorama: averaged spectrum trace + scrolling waterfall.
 * Input: one row of LCD_W column magnitudes in dB (from dsp/spec_fft). */
#ifndef SPECTRUM_H
#define SPECTRUM_H
#include <stdint.h>
#include <stdbool.h>
#include "gfx.h"

#define SPEC_W     480
#define WF_ROWS    128
#define SPEC_NPAL  12            /* waterfall palettes */
#define SPEC_NLINE 8             /* trace colours (0 = theme) */
#define SPEC_NLAB  16            /* station names over the trace (ui/stations.c) */
#define SPEC_LAB_LEN 14

typedef struct {
    float   avg_db[SPEC_W];
    uint8_t wf[WF_ROWS][SPEC_W];      /* palette indices, ring */
    int     wf_head;
    float   ref_db, range_db;         /* top of scale and span (stock "FFT scale") */
    int     marker_x;                 /* tuned-frequency marker column, -1 none */
    float   avg_k;                    /* averaging factor (stock "FFT ave") */
    int     band_x0, band_x1;         /* receive passband shading (stock cyan band), -1 none */
    int     pal_id;                   /* waterfall palette 0..SPEC_NPAL-1 (stock "FFT color") */
    uint8_t fill_mode;                /* 0 SOLID 1 GRADIENT 2 LINE 3 PALETTE 4 BARS 5 GLOW */
    uint8_t line_id;                  /* 0 = theme colours, 1..SPEC_NLINE-1 = fixed trace colour */
    uint8_t peak_on, grid_on;         /* peak-hold line, background grid */
    float   peak_db[SPEC_W];
    float   wf_gain_db;               /* waterfall brightness offset (stock "WTF Gain") */
    float   wf_gamma;                 /* waterfall contrast curve: level = x^gamma, 1.0 = linear ("WTF gamma" / 10) */
    /* trace panel colours (0xRRGGBB), set by the UI theme; spec_init() gives the stock look */
    gfx_color_t c_bg, c_grid, c_fill, c_top, c_band, c_mark, c_lab, c_lab_dim;
    /* Station names over the trace (ui/stations.c, ported from upstream cooee.sdr): filled in
     * ui.c's stn_labels() before each redraw, drawn by spec_draw_at() over the trace panel. */
    int     n_lab;
    struct { int16_t x, col; uint8_t row, bright; char t[SPEC_LAB_LEN + 1]; } lab[SPEC_NLAB];
    /* Auto level (ported from upstream cooee.sdr, DL8LDN): when auto_on, ref_db/range_db are set
     * each row from the noise floor and the signals instead of FFT max/min, and the waterfall
     * colours follow the noise too (auto_level() in spectrum.c) instead of wf_gain_db/wf_gamma.
     * au_c0..au_c1 are the columns the floor is taken from (c1 <= c0: all). */
    bool    auto_on, au_valid;
    float   au_floor, au_head;        /* smoothed noise floor (dB) and the peaks above it (the 4th strongest column) */
    float   au_peak;                  /* the strongest column above the floor (dB): the trace's top */
    float   au_spread;                /* how far the noise reaches above the floor (dB) */
    uint8_t au_settle;                /* rows left that take the floor at once (spec_auto_settle) */
    uint8_t au_still;                 /* rows since the dial last moved (spec_auto_tuned) */
    bool    au_pend;                  /* the dial has left the span the scale was set on: settle once it rests */
    int     au_c0, au_c1;
    uint32_t au_hz, au_now_hz;        /* the dial when the scale last settled, and now (0: not yet told) */
} spec_t;

void spec_init(spec_t *s);
void spec_push(spec_t *s, const float *col_db);                 /* trace + one waterfall row */
void spec_push_ex(spec_t *s, const float *col_db, int add_row); /* trace always, waterfall row only when add_row */
/* a band, zoom or gain change: follow the new noise floor at once for a few rows */
void spec_auto_settle(spec_t *s);
/* the dial moved (span_hz: the width shown). Within the span the scale stays, as it does while
 * the knob turns; once the dial has left the span it was set on and rests for a few rows,
 * spec_auto_settle() runs on its own. */
void spec_auto_tuned(spec_t *s, uint32_t hz, uint32_t span_hz);
void spec_draw(spec_t *s, int x, int y, int h_spec, int h_wf);
void spec_draw_at(spec_t *s, int x, int y, int h_spec, int y_wf, int h_wf);
gfx_color_t spec_palette(uint8_t v);
#endif
