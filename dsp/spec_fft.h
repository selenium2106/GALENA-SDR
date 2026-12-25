/* spec_fft.h — panorama FFT: 2048 complex IQ frames @160 kHz (78 Hz/bin) -> 480
 * columns (dB), peak-hold within a column. Column 240 = LO + centre_hz (the caller
 * passes dial - LO, so the tuned frequency is always in the middle at every zoom).
 * Zoom 1/2/4 = 160/80/40 kHz span (stock "spectrum magnification 1x/2x/4x").
 * Columns outside the +-80 kHz I/Q band (at x1, the edge on the far side of the
 * shift) read SPEC_NO_DATA_DB. */
#ifndef SPEC_FFT_H
#define SPEC_FFT_H
#include <stdint.h>
#define SPEC_FFT_N    2048
#define SPEC_COLS     480
#define SPEC_NO_DATA_DB (-140.0f)
void  spec_fft_init(void);
/* iq: SPEC_FFT_N stereo int16 frames as delivered by the SAI (L=Q, R=I). */
void  spec_fft_columns(const int16_t *iq, int iq_swap, int q_invert, int zoom, float centre_hz, float *col_db);
float spec_fft_hz_per_col(int zoom);
/* DC reject: the tuner's own DC spike sits at 0 Hz of the I/Q band, i.e. at column 240 - centre_hz / Hz-per-column.
 * Replaces the 5 columns around it with a straight line between the columns on each side. */
void  spec_fft_dc_reject(float *col_db, int zoom, float centre_hz);
#endif
