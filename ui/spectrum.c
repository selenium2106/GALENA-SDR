/* spectrum.c — see spectrum.h */
#include "spectrum.h"
#include <string.h>
#include <math.h>

void spec_init(spec_t *s)
{
    memset(s, 0, sizeof *s);
    for (int i = 0; i < SPEC_W; ++i) s->avg_db[i] = -140.0f;
    s->wf_gamma = 1.0f; s->ref_db = -20.0f; s->range_db = 90.0f; s->marker_x = -1; s->avg_k = 0.35f;
    s->band_x0 = s->band_x1 = -1; s->grid_on = 1;
    for (int i = 0; i < SPEC_W; ++i) s->peak_db[i] = -140.0f;
    s->c_bg = RGB(0, 0, 24); s->c_grid = RGB(24, 32, 64); s->c_fill = RGB(30, 90, 160);
    s->c_top = RGB(255, 255, 160); s->c_band = RGB(20, 70, 100); s->c_mark = RGB(255, 40, 40);
    s->c_lab = RGB(242, 179, 61); s->c_lab_dim = RGB(150, 160, 172);
}

static uint8_t level(const spec_t *s, float db)
{
    float v = (db - (s->ref_db - s->range_db)) / s->range_db;
    if (v < 0) v = 0; else if (v > 1) v = 1;
    if (s->wf_gamma != 1.0f && v > 0.0f) v = powf(v, s->wf_gamma);
    return (uint8_t)(v * 255.0f);
}

/* Auto level (ported from upstream cooee.sdr, DL8LDN, issue #24/#29): the noise floor (40th
 * percentile of the columns with data) sits AU_BELOW above the bottom, the strongest column
 * AU_ABOVE under the top (an AM carrier is one to three columns wide, and with only the 4th
 * strongest it would run off the top). The waterfall colours still take the 4th strongest, so a
 * single birdie does not dim the rest. A floor jump (band, attenuator) is taken at once; the
 * span opens fast and closes slowly. */
#define AU_LO     (-200)
#define AU_BINS   256                 /* 1 dB each */
#define AU_NODATA (-139.5f)           /* above SPEC_NO_DATA_DB (dsp/spec_fft.h) */
#define AU_BELOW  6.0f
#define AU_ABOVE  4.0f
#define AU_MIN    35.0f
#define AU_MAX    100.0f              /* 1 dB a pixel on a 100 px trace; a strong carrier over a quiet floor still fits */
#define AU_JUMP   12.0f
#define AU_SETTLE 15                  /* rows after spec_auto_settle() that take the floor at once */
#define AU_STILL  3                   /* rows the dial rests before a move off the span settles the scale */
/* waterfall colours in automatic mode (instead of "Waterfall gain" and "gamma"): 0 from
 * AU_DARK under the floor, AU_NOISE_LV at the top of the noise, 255 at the strong signals */
#define AU_DARK     3.0f
#define AU_NOISE_LV 40.0f
#define AU_COL_MIN  25.0f             /* noise only: the colours still span this much */
#define AU_COL_MAX  50.0f             /* stronger signals saturate, the weak keep their colour */
#define AU_GAMMA    0.7f

static int au_nth(const uint16_t *h, int nth)        /* the bin of the nth smallest, from 0 */
{
    int b = 0, sum = 0;
    for (; b < AU_BINS - 1; ++b) if ((sum += h[b]) > nth) break;
    return b;
}

static void auto_scale(spec_t *s, const float *col_db)
{
    uint16_t all[AU_BINS] = { 0 }, part[AU_BINS] = { 0 };
    int n_all = 0, n_part = 0;
    for (int i = 0; i < SPEC_W; ++i) {
        if (col_db[i] <= AU_NODATA) continue;
        int b = (int)(s->avg_db[i] - (float)AU_LO);
        b = b < 0 ? 0 : b >= AU_BINS ? AU_BINS - 1 : b;
        all[b]++; n_all++;
        if (s->au_c1 <= s->au_c0 || (i >= s->au_c0 && i <= s->au_c1)) { part[b]++; n_part++; }
    }
    if (s->au_pend && ++s->au_still >= AU_STILL) spec_auto_settle(s);   /* the dial rests, off the old span */
    if (n_all < 8 || n_part < 8) return;
    const float nf = (float)(AU_LO + au_nth(part, n_part * 2 / 5)) + 0.5f;
    const float head = (float)(AU_LO + au_nth(all, n_all - 4)) + 0.5f - nf;
    const float peak = (float)(AU_LO + au_nth(all, n_all - 1)) + 0.5f - nf;
    float spread = 2.0f * (nf - 0.5f - (float)(AU_LO + au_nth(part, n_part / 10)));
    if (spread < 2.0f) spread = 2.0f; else if (spread > 8.0f) spread = 8.0f;
    if (!s->au_valid || s->au_settle || fabsf(nf - s->au_floor) > AU_JUMP) {
        if (s->au_settle) s->au_settle--;
        s->au_floor = nf; s->au_head = head; s->au_peak = peak; s->au_spread = spread; s->au_valid = true;
    } else {
        s->au_floor += 0.1f * (nf - s->au_floor);
        s->au_spread += 0.1f * (spread - s->au_spread);
        s->au_head += (head > s->au_head ? 0.3f : 0.03f) * (head - s->au_head);
        s->au_peak += (peak > s->au_peak ? 0.3f : 0.03f) * (peak - s->au_peak);
    }
    float range = AU_BELOW + s->au_peak + AU_ABOVE;
    if (range < AU_MIN) range = AU_MIN; else if (range > AU_MAX) range = AU_MAX;
    s->range_db = range; s->ref_db = s->au_floor - AU_BELOW + range;
}

static uint8_t auto_level(const spec_t *s, float db)
{
    const float lo = s->au_floor - AU_DARK, nt = s->au_floor + s->au_spread;
    float head = s->au_head;
    if (head < AU_COL_MIN) head = AU_COL_MIN; else if (head > AU_COL_MAX) head = AU_COL_MAX;
    if (db <= lo) return 0;
    if (db <= nt) return (uint8_t)(AU_NOISE_LV * (db - lo) / (nt - lo));
    float v = (db - nt) / (s->au_floor + head - nt);
    if (v > 1) v = 1;
    return (uint8_t)(AU_NOISE_LV + (255.0f - AU_NOISE_LV) * powf(v, AU_GAMMA));
}

void spec_auto_settle(spec_t *s) { s->au_settle = AU_SETTLE; s->au_pend = false; s->au_hz = s->au_now_hz; }

/* A move within the span shows the same band: its floor stays. While the knob turns fast each step can be
 * over 50 kHz, and a settle on every one made the floor jump about; so wait until the dial rests, then
 * settle once if it has left the span the scale was set on (a keypad, memory or band jump, or a long spin). */
void spec_auto_tuned(spec_t *s, uint32_t hz, uint32_t span_hz)
{
    if (!s->au_hz) s->au_hz = hz;
    s->au_now_hz = hz; s->au_still = 0;
    if ((hz > s->au_hz ? hz - s->au_hz : s->au_hz - hz) > span_hz) s->au_pend = true;
}

void spec_push(spec_t *s, const float *col_db) { spec_push_ex(s, col_db, 1); }

void spec_push_ex(spec_t *s, const float *col_db, int add_row)
{
    if (add_row) s->wf_head = (s->wf_head + WF_ROWS - 1) % WF_ROWS;    /* newest row on top */
    for (int i = 0; i < SPEC_W; ++i) {
        s->avg_db[i] += s->avg_k * (col_db[i] - s->avg_db[i]);
        s->peak_db[i] = s->avg_db[i] > s->peak_db[i] - 0.25f ? s->avg_db[i] : s->peak_db[i] - 0.25f;   /* falls 0.25 dB per row */
    }
    if (s->auto_on) auto_scale(s, col_db);
    else s->au_valid = false;
    /* waterfall: the time-averaged level (FFT ave sets how much), softened 1-2-1 across the frequency. The raw FFT of noise
     * swings by several dB from bin to bin and frame to frame: drawn as it is, the picture looks like sandpaper. */
    if (!add_row) return;
    for (int i = 0; i < SPEC_W; ++i) {
        const float l = s->avg_db[i > 0 ? i - 1 : i], c = s->avg_db[i], r = s->avg_db[i < SPEC_W - 1 ? i + 1 : i];
        const float db = 0.25f * l + 0.5f * c + 0.25f * r;
        s->wf[s->wf_head][i] = s->auto_on && s->au_valid ? auto_level(s, db) : level(s, db + s->wf_gain_db);
    }
}

static int s_pal_id;
gfx_color_t spec_palette(uint8_t v)
{
    /* 0: black -> blue -> cyan -> yellow -> red -> white (default)
     * 1: green phosphor, 2: grey scale, 3: blue -> white */
    static const uint8_t P[SPEC_NPAL][6][3] = {
        { {0,0,0}, {0,0,200}, {0,200,220}, {240,230,0}, {240,30,0}, {255,255,255} },        /* 0 RAINBOW */
        { {0,0,0}, {0,40,0}, {0,110,20}, {40,200,40}, {160,255,120}, {255,255,255} },       /* 1 GREEN phosphor */
        { {0,0,0}, {40,40,40}, {90,90,90}, {150,150,150}, {210,210,210}, {255,255,255} },   /* 2 GREY */
        { {0,0,0}, {0,0,90}, {20,60,180}, {80,140,255}, {180,210,255}, {255,255,255} },     /* 3 BLUE */
        { {0,0,0}, {60,0,0}, {190,30,0}, {255,120,0}, {255,220,60}, {255,255,255} },        /* 4 FIRE */
        { {0,0,0}, {0,20,60}, {0,90,150}, {0,180,210}, {150,235,245}, {255,255,255} },      /* 5 ICE */
        { {13,8,135}, {84,2,163}, {156,23,158}, {204,71,120}, {248,149,64}, {240,249,33} }, /* 6 PLASMA */
        { {68,1,84}, {65,68,135}, {42,120,142}, {34,168,132}, {122,209,81}, {253,231,37} }, /* 7 VIRIDIS */
        { {0,0,4}, {59,15,112}, {140,41,129}, {222,73,104}, {254,159,109}, {252,253,191} }, /* 8 MAGMA */
        { {0,0,0}, {40,20,0}, {110,60,0}, {200,120,0}, {255,190,50}, {255,245,200} },       /* 9 AMBER */
        { {48,18,59}, {62,155,254}, {24,214,203}, {164,250,60}, {251,167,32}, {122,4,3} },  /* 10 SPECTRUM */
        { {0,0,0}, {40,0,80}, {180,0,200}, {255,0,120}, {0,255,255}, {255,255,255} },       /* 11 NEON */
    };
    const uint8_t (*K)[3] = P[(unsigned)s_pal_id < SPEC_NPAL ? s_pal_id : 0];
    int seg = v * 5 / 256, f = (v * 5) % 256;
    const uint8_t *a = K[seg], *b = K[seg + 1 > 5 ? 5 : seg + 1];
    return RGB(a[0] + (b[0] - a[0]) * f / 255, a[1] + (b[1] - a[1]) * f / 255, a[2] + (b[2] - a[2]) * f / 255);
}

typedef struct {
    const spec_t *s; int h;
    uint8_t top[SPEC_W], peak[SPEC_W];
    gfx_color_t c_line, c_fill;              /* effective trace colours (theme or the chosen one) */
    const gfx_font_t *f;                                  /* the labels' glyphs: font_tiny */
    const uint8_t *g[SPEC_NLAB][SPEC_LAB_LEN];             /* each label character's glyph data, NULL none */
} trace_ctx;

/* GALENA's font format (ui/gfx.h): monospace cells, 4-bit alpha, 2 px/byte, row-major w*h;
 * glyph(f,c)/alpha() mirror the private helpers in gfx.c (not exported -- these are the same
 * lookup against the same public gfx_font_t fields). */
static const uint8_t *lab_glyph(const gfx_font_t *f, char c)
{
    const char *p = strchr(f->chars, c);
    return p && c != '\0' ? f->data + f->offs[p - f->chars] : NULL;
}
static int lab_alpha(const uint8_t *g, int gw, int x, int y)
{
    int idx = y * gw + x;
    return (g[idx >> 1] >> ((idx & 1) * 4)) & 0x0f;
}

/* the labels crossing this row, over what is already drawn: the glyphs' 4-bit alpha blended in.
 * Ported from upstream cooee.sdr (ui/spectrum.c row_labels()), against GALENA's own font format. */
static void row_labels(const trace_ctx *t, int row, uint8_t *p0, int w)
{
    const gfx_font_t *f = t->f;
    for (int i = 0; i < t->s->n_lab; ++i) {
        const int gy = row - t->s->lab[i].row * f->h;
        if (gy < 0 || gy >= f->h) continue;
        const gfx_color_t c = t->s->lab[i].bright ? t->s->c_lab : t->s->c_lab_dim;
        const int cr = (int)(c >> 16 & 255), cg = (int)(c >> 8 & 255), cb = (int)(c & 255);
        if (gy >= f->h - 2 && t->s->lab[i].col >= 0 && t->s->lab[i].col < w) {   /* the tick: 3 px wide, 2 rows */
            for (int x = t->s->lab[i].col - 1; x <= t->s->lab[i].col + 1; ++x)
                if (x >= 0 && x < w && (x == t->s->lab[i].col || gy == f->h - 2)) gfx_put(p0 + 3 * x, c);
        }
        for (int k = 0; k < SPEC_LAB_LEN && t->s->lab[i].t[k]; ++k) {
            const uint8_t *g = t->g[i][k];
            if (!g) continue;
            for (int gx = 0; gx < f->w; ++gx) {
                const int x = t->s->lab[i].x + k * f->w + gx;
                if (x < 0 || x >= w) continue;
                const int a = lab_alpha(g, f->w, gx, gy);
                if (!a) continue;
                uint8_t *q = p0 + 3 * x;
#ifdef LCD_SWAP_RB
                const int r0 = q[2], b0 = q[0];
#else
                const int r0 = q[0], b0 = q[2];
#endif
                const int g0 = q[1];
                gfx_put(q, RGB(r0 + (cr - r0) * a / 15, g0 + (cg - g0) * a / 15, b0 + (cb - b0) * a / 15));
            }
        }
    }
}

/* trace colour choices 1..7 (0 = the theme's) */
static gfx_color_t line_colour(int id)
{
    static const gfx_color_t C[SPEC_NLINE] = { 0, RGB(255,255,255), RGB(255,235,60), RGB(60,255,90),
                                               RGB(60,230,255), RGB(255,150,30), RGB(255,60,60), RGB(255,80,230) };
    return C[(unsigned)id < SPEC_NLINE ? id : 1];
}
/* c scaled by num/256 */
static gfx_color_t shade(gfx_color_t c, int num)
{
    return RGB((((c >> 16) & 255) * num) >> 8, (((c >> 8) & 255) * num) >> 8, ((c & 255) * num) >> 8);
}

static void row_trace(int row, uint8_t *p, int w, void *vctx)
{
    trace_ctx *t = vctx;
    const spec_t *sp = t->s;
    const int from_bottom = t->h - 1 - row;
    const int grid = sp->grid_on && (row % (t->h / 4) == 0);
    for (int x = 0; x < w; ++x, p += 3) {
        gfx_color_t c = sp->c_bg;
        if (grid || (sp->grid_on && x % 60 == 0)) c = sp->c_grid;
        if (x >= sp->band_x0 && x <= sp->band_x1) c = sp->c_band;
        const int top = t->top[x];
        switch (sp->fill_mode) {
        case 2: {                                         /* LINE: a connected 2 px outline, no fill */
            int lo = top;
            if (x > 0 && t->top[x - 1] < lo) lo = t->top[x - 1];
            if (x + 1 < w && t->top[x + 1] < lo) lo = t->top[x + 1];
            if (from_bottom <= top && from_bottom >= (lo < top - 1 ? lo : top - 1)) c = t->c_line;
            break; }
        default:
            if (from_bottom < top) {
                gfx_color_t f = t->c_fill;
                const int d = top - from_bottom;                                   /* depth under the line */
                switch (sp->fill_mode) {
                case 1: f = shade(t->c_fill, 80 + 176 * from_bottom / top); break;   /* GRADIENT: dim foot, bright at the line */
                case 3: f = spec_palette((uint8_t)(from_bottom * 255 / (t->h - 1))); break;   /* PALETTE: waterfall colours by height */
                case 4: if (x % 3 == 2) f = c; break;                                /* BARS: every third column empty */
                case 5: f = d > 28 ? c : shade(t->c_fill, 256 - d * 9); break;       /* GLOW: fades out within 28 px */
                }
                c = f;
            } else if (from_bottom == top) c = t->c_line;
            break;
        }
        if (sp->peak_on && from_bottom == t->peak[x] && t->peak[x] > top) c = RGB(235, 235, 235);
        if (x == sp->marker_x) c = sp->c_mark;
        gfx_put(p, c);
    }
    if (sp->n_lab) row_labels(t, row, p - 3 * w, w);
}

typedef struct { const spec_t *s; uint8_t pal[256][3]; } wf_ctx;

static void row_wf(int row, uint8_t *p, int w, void *vctx)
{
    wf_ctx *c = vctx;
    const uint8_t *src = c->s->wf[(c->s->wf_head + row) % WF_ROWS];
    for (int x = 0; x < w; ++x, p += 3) {
        const uint8_t *q = c->pal[src[x]];
        p[0] = q[0]; p[1] = q[1]; p[2] = q[2];
    }
}

void spec_draw(spec_t *s, int x, int y, int h_spec, int h_wf) { spec_draw_at(s, x, y, h_spec, y + h_spec, h_wf); }

void spec_draw_at(spec_t *s, int x, int y, int h_spec, int y_wf, int h_wf)
{
    /* ~1.9 KB with the label glyph pointers (g[][]) added for Stations: DTCM is nearly full
     * (99.61% per the last build), so this goes in AXI SRAM instead, same as ui.c's s_wctx. */
    static trace_ctx t __attribute__((section(".axisram")));
    t.s = s; t.h = h_spec;
    for (int i = 0; i < SPEC_W; ++i) {
        t.top[i]  = (uint8_t)(level(s, s->avg_db[i]) * (h_spec - 1) / 255);
        t.peak[i] = (uint8_t)(level(s, s->peak_db[i]) * (h_spec - 1) / 255);
    }
    if (s->line_id) { t.c_line = line_colour(s->line_id); t.c_fill = shade(t.c_line, 100); }
    else            { t.c_line = s->c_top;                t.c_fill = s->c_fill; }
    t.f = &font_tiny;
    for (int i = 0; i < s->n_lab && i < SPEC_NLAB; ++i)
        for (int k = 0; k < SPEC_LAB_LEN; ++k) t.g[i][k] = s->lab[i].t[k] ? lab_glyph(t.f, s->lab[i].t[k]) : NULL;
    gfx_rows(x, y, SPEC_W, h_spec, row_trace, &t);
    static wf_ctx w; static int pal_ready;
    w.s = s;
    if (!pal_ready || s_pal_id != s->pal_id) {
        s_pal_id = s->pal_id;
        for (int i = 0; i < 256; ++i) gfx_put(w.pal[i], spec_palette((uint8_t)i));
        pal_ready = 1;
    }
    gfx_rows(x, y_wf, SPEC_W, h_wf < WF_ROWS ? h_wf : WF_ROWS, row_wf, &w);
}
