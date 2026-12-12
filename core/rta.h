/* Liza's analyser: the sound's level in 31 one-third-octave bands, 20 Hz to 20 kHz (the ISO centres),
 * with Fast or Slow response, flat, A or C weighting, and a peak hold on each band. Plain C.
 *
 * The microphone's task feeds samples (rta_feed); the analysis task works out a new set of levels
 * whenever another hop have come (rta_step): a Hann window over the last n samples (the FFT's size), their
 * power spectrum, and each band the power of the bins inside it (bins on an edge shared). The screen
 * reads the latest set at any time (rta_view). Levels are dB from a full-scale sine (0 dBFS). */
#pragma once
#include <math.h>
#include <stdbool.h>

#define RTA_BANDS 31
#define RTA_N_MAX 16384                 /* the largest FFT: 341 ms at 48 kHz, a bin every 2.9 Hz */
#define RTA_N_DEF 16384
#define RTA_HOP_DEF 2048                /* a new set every 43 ms at 48 kHz (23 a second) */
#define RTA_FLOOR -120.0f

extern const float RTA_FC[RTA_BANDS];   /* 20, 25, 31.5 ... 20000 */

/* The response: how the levels are smoothed (on power, for the bars, the line and the total). An
 * exponential average with a time constant (Fast 125 ms and Slow 1 s, as a sound level meter's, and
 * others), or RTA_AVG: a true average of every set since it started, each counting the same, for as
 * long as it runs (Clear, a new response, weighting or FFT size start it again). */
#define RTA_RESPONSES 8
extern const float RTA_TAU[RTA_RESPONSES];      /* seconds: 0.125, 0.25, 0.5, 1, 2, 5, 10; 0 for the average */
enum { RTA_FAST = 0, RTA_SLOW = 3, RTA_AVG = 7 };
float rta_avg_secs(void);               /* how much sound the average holds so far (RTA_AVG), seconds */
enum { RTA_FLAT, RTA_A, RTA_C };

typedef struct {
    float level[RTA_BANDS];             /* dBFS, weighted, with the response's smoothing */
    float peak[RTA_BANDS];              /* the highest lately: held 2 s, then falling 20 dB a second */
    float total;                        /* all the bands together, dBFS */
    unsigned seq;                       /* sets so far */
} rta_view_t;

bool rta_init(int rate);                /* (again when the rate changes); false: no memory */
void rta_feed(const float *x, int n);   /* the microphone's samples, mono, at its rate */
bool rta_step(void);                    /* true: a new set was worked out (call until false) */
void rta_settings(int response, int weighting);
/* The FFT's size (4096, 8192 or 16384) and the hop (samples between sets: 256 to n/2); taken up by the
 * analysis at its next set (the levels and peaks start again). Bigger n: finer detail, slower to follow;
 * smaller hop: more sets a second, more work. rta_size_ok: whether the pair is allowed (about half a
 * core at most, by rta_load_est). */
void rta_size(int n, int hop);
bool rta_size_ok(int n, int hop);
float rta_load_est(int n, int hop);     /* a core's share, roughly (scaled from a measured 22% at 16384 every 2048) */
int rta_n(void);                        /* the size in use */
int rta_hop(void);
void rta_hold_clear(void);

/* Finer bars: 1/6 or 1/12 octave bands (61 or 121, at 1000 * 2^(k/6) or 2^(k/12) Hz, 19.7 Hz to 20.2 kHz),
 * worked out as the 31 are (the same weighting, response and peak hold), besides them. rta_bars_res: 3 (the
 * 31 only), 6 or 12, taken up at the next set (the fine levels start again). rta_fine: the latest centres,
 * levels and peaks (dBFS), how many (0: none yet, or 1/3 octave). Low down the bands get narrower than the
 * FFT's detail: with a 16384 FFT a tone reads true from about 100 Hz up at 1/12 octave and 50 Hz at 1/6;
 * below, it reads low and spreads into the next bands (noise still reads right). A smaller FFT: higher. */
#define RTA_FINE_MAX 128

/* The visualiser: nbars bars from 30 Hz to 16 kHz, the lowest a bin each, then wider by a constant ratio (at
 * 4096 points and 128 bars: a bin each to about 310 Hz, then 1/18 octave). Each is its bins' power, flat
 * (no weighting or calibration), up at once and down RTA_VIS_FALL dB a second, with a cap held 0.4 s then
 * falling 15 dB a second. While it's on (nbars > 0) the spectrogram, line and fine bands aren't worked out.
 * rta_vis_get: the latest levels and caps (dBFS), how many (0: off, or not yet), and a count of sets. */
#define RTA_VIS_MAX 128
#define RTA_VIS_FALL 50.0f
void rta_vis(int nbars);
int rta_vis_get(float *level, float *peak, unsigned *count);
void rta_bars_res(int per_oct);
int rta_fine(float *fc, float *level, float *peak);
void rta_view(rta_view_t *out);

/* The spectrogram: with each set, a column of RTA_ROWS levels on a log scale of frequency, row 0 at
 * 20 Hz and the top row at 20 kHz, weighted as the bands are but not smoothed. Where a row covers
 * several bins it shows the loudest (a tone stays a sharp line); where a bin covers several rows they
 * share it, read between bins. A level is (dB + 120) * 2, 0..255 (0.5 dB steps; a full-scale sine's
 * peak reads 0 dB). The columns wait in a ring of RTA_COLS for the screen. */
#define RTA_ROWS 400
#define RTA_COLS 64
#define RTA_ROW_HZ(r) (20.0f * powf(1000.0f, (float)(r) / (RTA_ROWS - 1)))
/* The next column after *seen (the columns made so far), into col; false: none new. If the screen has
 * fallen more than RTA_COLS behind, it skips to the oldest still kept. */
bool rta_spec_next(unsigned *seen, unsigned char *col);
unsigned rta_spec_count(void);          /* columns made so far */

/* The line: the spectrum at RTA_LINE_PTS points on a log scale of frequency (20 Hz to 20 kHz), each
 * the loudest bin near it (read between bins below one a point), in dB against a full-scale sine's peak
 * (as the spectrogram), weighted, with the response's smoothing and a peak hold, as the bars. */
#define RTA_LINE_PTS 944
#define RTA_LINE_HZ(i) (20.0f * powf(1000.0f, (float)(i) / (RTA_LINE_PTS - 1)))
void rta_line(float *level, float *peak);   /* the latest (RTA_LINE_PTS each) */
float rta_weight_db(float hz, int weighting);   /* (the A and C curves, IEC 61672) */
