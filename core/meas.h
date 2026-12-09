/*
 * SPDX-FileCopyrightText: 2026 S. Rae
 * SPDX-License-Identifier: Apache-2.0
 */
/* Measuring a speaker (or anything) with a sweep: Farina's exponential sine sweep.
 *
 * The sweep runs from 15 Hz to 22 kHz in 2^17 samples (2.73 s at 48 kHz), faded in over 50 ms and out
 * over 10 ms. The recording starts 0.3 s before it and runs 1.2 s after it (the room's tail, and the
 * delay of the output and the microphone).
 *
 * meas_analyse deconvolves the recording by the sweep (H = Y.conj(X) / (|X|^2 + e), zero outside
 * 18 Hz - 21 kHz) into an impulse response. Its peak is the sound's arrival. The response is the
 * FFT of the 500 ms from 1 ms before the peak (so a room's first half second, as Music Only does).
 *
 * An exponential sweep puts each harmonic's impulse response before the main one, by L ln k (L the
 * sweep's rate constant: 0.26 s for the 2nd, 0.41 s for the 3rd). Each is windowed and its spectrum
 * read at k times each frequency: the level of the k-th harmonic made by a tone at that frequency.
 * So the distortion comes from the same sweep, at every frequency.
 *
 * Everything is on the line view's grid: MEAS_PTS points from 20 Hz to 20 kHz on a log scale. The
 * levels are in dB against the sweep (0 dB: what came in is as loud as what went out); the
 * harmonics are at the fundamental's frequency (so a harmonic curve 40 dB below the response is 1%). */
#pragma once
#include <stdbool.h>

#define MEAS_RATE     48000
#define MEAS_SWEEP_N  131072                    /* 2^17 */
#define MEAS_N        262144                    /* 2^18: the deconvolution's FFT (5.46 s) */
#define MEAS_PRE      (MEAS_RATE * 3 / 10)      /* recording before the sweep: 0.3 s */
#define MEAS_TAIL     (MEAS_RATE * 12 / 10)     /* after it: 1.2 s */
#define MEAS_REC_N    (MEAS_PRE + MEAS_SWEEP_N + MEAS_TAIL)
#define MEAS_PTS      944
#define MEAS_HZ(i)    (20.0f * powf(1000.0f, (float)(i) / (MEAS_PTS - 1)))
#define MEAS_NONE     (-200.0f)                 /* no reading (a harmonic above 20 kHz) */
#define MEAS_IR_PRE   48                        /* the impulse response kept: from 1 ms before its peak */
#define MEAS_IR_N     (MEAS_IR_PRE + 24000)     /* to 500 ms after (the response's window) */
#define MEAS_RT_BANDS 6                         /* reverberation time: octaves 125 Hz to 4 kHz */
extern const float MEAS_RT_FC[MEAS_RT_BANDS];
#define MEAS_RT_LEN   MEAS_RATE                 /* (worked out over 1 s from the peak) */

typedef struct {
    float resp[MEAS_PTS];                       /* dB */
    float h2[MEAS_PTS], h3[MEAS_PTS];           /* the 2nd and 3rd harmonics, dB, at the fundamental's frequency */
    float thd[MEAS_PTS];                        /* the 2nd to 5th together */
    float noise[MEAS_PTS];                      /* the noise floor, as the 2nd harmonic would read it (where
                                                 * H2 or H3 is near it, they are noise, not distortion) */
    float ir[MEAS_IR_N];                        /* the impulse response (its peak at MEAS_IR_PRE) */
    float rt[MEAS_RT_BANDS];                    /* reverberation time (RT60 from T30 or T20), s; 0 if it can't be read */
    float delay_ms;                             /* the arrival, from the sweep's start (with the system's own delay) */
    float snr_db;                               /* the impulse response's peak above its noise */
    float rec_peak;                             /* the recording's largest sample (1: clipped) */
} meas_result_t;

enum { MEAS_OK, MEAS_NOMEM, MEAS_QUIET };

void meas_make_sweep(float *x, float amp);      /* MEAS_SWEEP_N samples, peak amp */
/* rec: n samples (at most MEAS_N), the sweep starting at MEAS_PRE. yield (if any) is called now and then. */
int meas_analyse(const float *sweep, const float *rec, int n, meas_result_t *r, void (*yield)(void));
/* Reverberation time in each octave band, from n samples of an impulse response starting with its
 * peak: the band's energy, integrated backwards (Schroeder) down to where it meets the noise (less
 * the noise), and the slope of a straight line fitted from -5 to -35 dB (T30), or to -25 dB (T20)
 * where it doesn't fall that far, as the time to fall 60 dB. 0 where it doesn't fall 25 dB. In the
 * bass a single measurement varies more (a few modes, not a dense tail): +-20% at 125 Hz. */
void meas_rt(const float *ir, int n, float *rt);
/* Gating: the response from the kept impulse response, only its first win_ms after the arrival (so
 * leaving out the reflections that come later). resp in dB on the grid, as r->resp. Returns the lowest
 * frequency the window holds (1000 / win_ms Hz: below it the curve isn't the speaker alone), or -1 if
 * there wasn't the memory. At 500 ms it's r->resp. */
float meas_gate(const float *ir, float win_ms, float *resp);
/* the first reflection, ms after the arrival (1 to 50 ms), from the kept impulse response; 0 if none */
float meas_first_reflection(const float *ir);
/* smooth a curve over a fraction of an octave (1/oct: 0 none), on power */
void meas_smooth(const float *in, float *out, float oct);
