/*
 * SPDX-FileCopyrightText: 2026 S. Rae
 * SPDX-License-Identifier: Apache-2.0
 */
/* Production testing: units measured against a reference made from one or more standards (known-good
 * units), for their sensitivity and their frequency response.
 *
 * Each measurement becomes a curve the same way: the response through the test's window (the room's
 * 500 ms, Auto: up to the first reflection, or a fixed time) and smoothed (a fraction of an octave).
 *
 * The reference: the standards' curves averaged (in dB), and how far each strays from that (the
 * spread: so the tolerance can be set knowing how much good units differ).
 *
 * Sensitivity: the curve's mean level (in dB) over its band (300 Hz to 3 kHz to start with), against
 * the reference's. Response: the curve, moved by that difference (so it's the shape that's checked,
 * not where the microphone happened to be), against the reference, over the check's range: within
 * the tolerance at every point. A unit passes if both do.
 *
 * Woofer polarity (if on): the impulse response, filtered to the woofer's band (80 to 400 Hz to start
 * with), from 1 ms before the arrival to 30 ms after, compared with the standards' (averaged): how
 * alike the two waveforms are, from +1 (the same) to -1 (the same, upside down), at the best of small
 * shifts in time (up to 0.5 ms, or a fifth of the band's top's period). A driver wired the wrong way
 * round has the same frequency response, so only this catches it. +0.5 or more passes; -0.5 or less is
 * reversed; between is unclear (measure it again). The tweeter isn't checked: reversed, it leaves a
 * dip or peak at the crossover, which the response check finds. The microphone, amplifier and jig
 * are the same for the standards and the units, so any inversion of theirs cancels.
 *
 * Tests are kept on the card (in liza/tests) as PRODUCT.lzt, with a log, PRODUCT_log.csv: a line a
 * unit tested, by its serial number (one tested again is marked a retest); and each unit's measurement
 * in liza/tests/PRODUCT/SERIAL.lzm (and .txt), which Development's Files can't see but a PC can. */
#pragma once
#include <stdbool.h>
#include "meas.h"

#define PT_TEXT 48
#define PT_MAX_STD 10
#define PT_POL_PRE 48                   /* the polarity's piece of the impulse response: from 1 ms before */
#define PT_POL_N (PT_POL_PRE + 1440)    /* to 30 ms after */
#define PT_POL_OK 0.5f

typedef struct {
    char product[PT_TEXT];
    int nstd;                           /* standards the reference is made from (1..PT_MAX_STD) */
    int level_db, out;                  /* the sweep: dBFS; 1 left, 2 right, 3 both */
    float win_ms;                       /* the window: 500 the room's, 0 Auto, or ms */
    float smooth_oct;                   /* smoothing, octaves (0 none) */
    float f_lo, f_hi, tol_db;           /* the response check: its range, and +- tolerance */
    float s_lo, s_hi, s_tol_db;         /* the sensitivity: its band, and +- tolerance */
    bool pol_on;                        /* the woofer's polarity checked */
    float p_lo, p_hi;                   /* its band */
    bool pol_have;                      /* pol_ref is there (from the standards measured) */
    float pol_ref[PT_POL_N];            /* the standards' band-filtered impulse responses, averaged */
    float pol_worst;                    /* the standards' lowest match with it */
    int have;                           /* standards measured so far */
    float ref[MEAS_PTS];                /* the reference (mean) curve, dB; MEAS_NONE where there's none */
    float spread[MEAS_PTS];             /* the standards' largest difference from it, dB */
    float ref_sens;                     /* the reference's sensitivity, dB */
} ptest_t;

typedef struct {
    bool pass, sens_ok, resp_ok, pol_ok;
    bool pol_checked;                   /* (false: off, or no reference for it) */
    float pol_r;                        /* the match: +1 the same, -1 reversed */
    float sens_dev;                     /* the unit's sensitivity against the reference, dB */
    float worst_dev, worst_hz;          /* its largest difference in shape (after sens_dev), and where */
    float bad_lo, bad_hi;               /* the range of frequencies outside the tolerance (0 if none) */
    char why[128];                      /* a line for the screen: "Response 5.3 dB low at 2.5 kHz (out of limits 2.2 kHz to 2.8 kHz)" */
} ptest_result_t;

void ptest_defaults(ptest_t *t);
/* a measurement into a test's curve (window, smoothing); false if there wasn't the memory */
bool ptest_curve(const ptest_t *t, const meas_result_t *r, float *curve);
float ptest_sens(const ptest_t *t, const float *curve);
/* the reference from n standards' curves (n >= 1) */
void ptest_build(ptest_t *t, const float *const *curves, int n);
/* a measurement's piece of impulse response for the polarity (PT_POL_N samples, in the test's band) */
void ptest_polband(const ptest_t *t, const meas_result_t *r, float *seg);
/* the polarity's reference from n standards' pieces (and how well each matches it: pol_worst) */
void ptest_build_pol(ptest_t *t, const float *const *segs, int n);
float ptest_pol_match(const ptest_t *t, const float *seg);   /* +1 .. -1 */
/* the check: the curve, and the polarity piece (NULL: not checked) */
float ptest_spread_max(const ptest_t *t);           /* the standards' largest difference, over the check's range */
void ptest_check(const ptest_t *t, const float *curve, const float *polseg, ptest_result_t *res);

bool ptest_save(const char *path, const ptest_t *t);
bool ptest_load(const char *path, ptest_t *t);
/* a unit's line in the log (with a header line if the log is new); the number of units logged so far;
 * whether a serial number is in it already */
bool ptest_log(const char *path, const char *serial, bool retest, const ptest_result_t *res);
int ptest_log_count(const char *path);
bool ptest_log_has(const char *path, const char *serial);
