/* Liza's analyser: the sound's level in 31 one-third-octave bands, 20 Hz to 20 kHz (the ISO centres),
 * with Fast or Slow response, flat, A or C weighting, and a peak hold on each band. Plain C.
 *
 * The microphone's task feeds samples (rta_feed); the analysis task works out a new set of levels
 * whenever another RTA_HOP have come (rta_step): a Hann window over the last RTA_N samples, their
 * power spectrum, and each band the power of the bins inside it (bins on an edge shared). The screen
 * reads the latest set at any time (rta_view). Levels are dB from a full-scale sine (0 dBFS). */
#pragma once
#include <stdbool.h>

#define RTA_BANDS 31
#define RTA_N 16384                     /* the FFT: 341 ms at 48 kHz, a bin every 2.9 Hz */
#define RTA_HOP 2048                    /* a new set every 43 ms at 48 kHz (23 a second) */
#define RTA_FLOOR -120.0f

extern const float RTA_FC[RTA_BANDS];   /* 20, 25, 31.5 ... 20000 */

enum { RTA_FAST, RTA_SLOW };            /* time constants 125 ms and 1 s, as a sound level meter's */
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
void rta_hold_clear(void);
void rta_view(rta_view_t *out);
float rta_weight_db(float hz, int weighting);   /* (the A and C curves, IEC 61672) */
