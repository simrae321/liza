/*
 * SPDX-FileCopyrightText: 2026 S. Rae
 * SPDX-License-Identifier: Apache-2.0
 */
/* Measuring with a sweep: see meas.h. */
#include "meas.h"
#include "cfft.h"
#include "cal.h"
#include <math.h>
#include <string.h>
#include <stdlib.h>

#ifdef ESP_PLATFORM
#include "esp_heap_caps.h"
#define BIG_ALLOC(n) heap_caps_malloc((n), MALLOC_CAP_SPIRAM)
#define BIG_FREE(p) heap_caps_free(p)
#else
#define BIG_ALLOC(n) malloc(n)
#define BIG_FREE(p) free(p)
#endif
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define F1       15.0f
#define F2       22000.0f
#define SPEC_N   32768                           /* the windowed responses' FFT */
#define WIN_PRE  48                              /* the main window: 1 ms before the peak */
#define WIN_LEN  24000                           /* to 500 ms after */
#define H_PRE    240                             /* a harmonic's window: 5 ms before its place */

const float MEAS_RT_FC[MEAS_RT_BANDS] = { 125, 250, 500, 1000, 2000, 4000 };

static float sweep_L(void) { return (float)MEAS_SWEEP_N / MEAS_RATE / logf(F2 / F1); }

void meas_make_sweep(float *x, float amp)
{
    /* f(t) = F1 e^(t/L): the frequency multiplied by the same small ratio each sample, the phase
     * added up (and kept within 0..2 pi, so float is exact enough) */
    const float L = sweep_L(), r = expf(1.0f / (MEAS_RATE * L));
    const int fin = MEAS_RATE / 20, fout = MEAS_RATE / 100;
    float f = F1, ph = 0;
    for (int i = 0; i < MEAS_SWEEP_N; i++) {
        float v = sinf(ph);
        if (i < fin) v *= 0.5f - 0.5f * cosf((float)M_PI * (float)i / (float)fin);
        if (i > MEAS_SWEEP_N - fout) v *= 0.5f - 0.5f * cosf((float)M_PI * (float)(MEAS_SWEEP_N - i) / (float)fout);
        x[i] = v * amp;
        ph += 2 * (float)M_PI * f / MEAS_RATE;
        if (ph >= 2 * (float)M_PI) ph -= 2 * (float)M_PI;
        f *= r;
    }
}

/* Real FFTs of n points, done as an n/2-point complex FFT of the samples taken in pairs (f made for n
 * points: its twiddles serve both). Half the work and half the memory of a complex FFT of n. */
static inline cpx_t cmul(cpx_t a, cpx_t b) { return (cpx_t){ a.re * b.re - a.im * b.im, a.re * b.im + a.im * b.re }; }
static inline cpx_t cconj(cpx_t a) { return (cpx_t){ a.re, -a.im }; }
static inline cpx_t tw_at(const cpx_t *tw, int k, int h) { return k < h ? tw[k] : (cpx_t){ -1, 0 }; }

/* z: n real samples, packed as n/2 complex (with room for one more); after: the bins 0..n/2 */
static void rfft(cfft_t *f, cpx_t *z, int n, void (*yield)(void))
{
    const int h = n / 2;
    const cpx_t *tw = cfft_twiddles(f);
    cfft_run_m(f, z, h, false, yield);
    z[h] = z[0];
    for (int k = 0; k <= h / 2; k++) {
        const int m = h - k;
        const cpx_t a = z[k], b = z[m];
        const cpx_t e = { (a.re + b.re) * 0.5f, (a.im - b.im) * 0.5f };     /* (a + b*) / 2: the even samples' */
        const cpx_t o = { (a.im + b.im) * 0.5f, (b.re - a.re) * 0.5f };     /* (a - b*) / 2j: the odd samples' */
        const cpx_t ok = cmul(tw_at(tw, k, h), o), om = cmul(tw_at(tw, m, h), cconj(o));
        z[k] = (cpx_t){ e.re + ok.re, e.im + ok.im };
        if (m != k) z[m] = (cpx_t){ e.re + om.re, -e.im + om.im };
    }
}

/* the bins 0..n/2 of a real signal's spectrum back to its n samples (packed in z, scaled by 1/n) */
static void irfft(cfft_t *f, cpx_t *z, int n, void (*yield)(void))
{
    const int h = n / 2;
    const cpx_t *tw = cfft_twiddles(f);
    for (int k = 0; k <= h / 2; k++) {
        const int m = h - k;
        const cpx_t A = z[k], B = z[m];
        const cpx_t e = { (A.re + B.re) * 0.5f, (A.im - B.im) * 0.5f };     /* (A + B*) / 2 */
        const cpx_t d = { (A.re - B.re) * 0.5f, (A.im + B.im) * 0.5f };     /* (A - B*) / 2 */
        const cpx_t ok = cmul(d, cconj(tw_at(tw, k, h)));                     /* the odd samples', at k */
        const cpx_t om = cmul((cpx_t){ -d.re, d.im }, cconj(tw_at(tw, m, h))); /* (B - A*) / 2, at m */
        z[k] = (cpx_t){ e.re - ok.im, e.im + ok.re };                         /* even + j odd */
        if (m != k) z[m] = (cpx_t){ e.re - om.im, -e.im + om.re };
    }
    cfft_run_m(f, z, h, true, yield);                                         /* (scaled by 1/h: right for n) */
}

/* the power spectrum (SPEC_N/2 bins) of len samples of the impulse response from 'start' (taken
 * round the end, as the deconvolution is circular), faded in over fin and out over its last quarter */
static void window_spec_n(cfft_t *f, cpx_t *z, float *pw, const float *ir, int n, int start, int len, int fin, void (*yield)(void));
static void window_spec(cfft_t *f, cpx_t *z, float *pw, const float *ir, int start, int len, int fin, void (*yield)(void))
{
    window_spec_n(f, z, pw, ir, MEAS_N, start, len, fin, yield);
}
/* (from n samples, taken round the end) */
static void window_spec_n(cfft_t *f, cpx_t *z, float *pw, const float *ir, int n, int start, int len, int fin, void (*yield)(void))
{
    float *x = (float *)z;
    memset(z, 0, sizeof(cpx_t) * (SPEC_N / 2 + 1));
    const int fout = len / 4;
    for (int i = 0; i < len && i < SPEC_N; i++) {
        float w = 1;
        if (i < fin) w = 0.5f - 0.5f * cosf((float)M_PI * (float)i / (float)fin);
        if (i > len - fout) w = 0.5f - 0.5f * cosf((float)M_PI * (float)(len - i) / (float)fout);
        x[i] = ir[((start + i) % n + n) % n] * w;
    }
    rfft(f, z, SPEC_N, yield);
    for (int k = 0; k < SPEC_N / 2; k++) pw[k] = z[k].re * z[k].re + z[k].im * z[k].im;
}

/* the power at frequency hz, over a point's width (its bins' mean; between bins if narrower) */
static float power_at(const float *pw, float hz)
{
    const float bin = (float)MEAS_RATE / SPEC_N, half = powf(1000.0f, 0.5f / (MEAS_PTS - 1));
    const float lo = hz / half / bin, hi = hz * half / bin;
    if (hi - lo >= 1) {
        int a = (int)ceilf(lo), b = (int)floorf(hi);
        if (b >= SPEC_N / 2) b = SPEC_N / 2 - 1;
        double s = 0;
        for (int k = a; k <= b; k++) s += pw[k];
        return b >= a ? (float)(s / (b - a + 1)) : 0;
    }
    const float x = hz / bin;
    int k = (int)x;
    if (k + 1 >= SPEC_N / 2) k = SPEC_N / 2 - 2;
    const float fr = x - (float)k;
    return pw[k] * (1 - fr) + pw[k + 1] * fr;
}

static float db(float p) { return p > 1e-20f ? 10 * log10f(p) : MEAS_NONE; }
/* the power at hz with the microphone's own level there taken off (cal.c; nothing with no calibration) */
static float uncal(float p, float hz) { const float c = cal_db(hz); return c != 0 ? p * powf(10, -c / 10) : p; }

int meas_analyse(const float *sweep, const float *rec, int n, meas_result_t *r, void (*yield)(void))
{
    int ret = MEAS_NOMEM;
    const int H = MEAS_N / 2;
    cfft_t *F = cfft_new(MEAS_N), *S = cfft_new(SPEC_N);
    cpx_t *Y = BIG_ALLOC(sizeof(cpx_t) * (H + 1)), *X = BIG_ALLOC(sizeof(cpx_t) * (H + 1));
    float *pw = NULL;
    cpx_t *z = NULL;
    if (!F || !S || !Y || !X) goto out;

    float *y = (float *)Y, *x = (float *)X;       /* the recording and the sweep, zero-padded, as reals */
    r->rec_peak = 0;
    for (int i = 0; i < MEAS_N; i++) {
        const float v = i < n ? rec[i] : 0;
        y[i] = v;
        if (fabsf(v) > r->rec_peak) r->rec_peak = fabsf(v);
        x[i] = i < MEAS_SWEEP_N ? sweep[i] : 0;
    }
    rfft(F, Y, MEAS_N, yield);
    rfft(F, X, MEAS_N, yield);
    float xmax = 0;
    for (int i = 0; i <= H; i++) { const float p = X[i].re * X[i].re + X[i].im * X[i].im; if (p > xmax) xmax = p; }
    const float eps = xmax * 1e-6f, bin = (float)MEAS_RATE / MEAS_N;
    for (int k = 0; k <= H; k++) {               /* H = Y.conj(X) / (|X|^2 + e), in the sweep's band */
        const float f = (float)k * bin;
        if (f < 18.0f || f > 21000.0f) { Y[k].re = Y[k].im = 0; continue; }
        const float xr = X[k].re, xi = X[k].im, d = xr * xr + xi * xi + eps, yr = Y[k].re, yi = Y[k].im;
        Y[k].re = (yr * xr + yi * xi) / d;
        Y[k].im = (yi * xr - yr * xi) / d;
    }
    BIG_FREE(X); X = NULL;
    irfft(F, Y, MEAS_N, yield);                   /* the impulse response, in place */
    cfft_free(F); F = NULL;
    const float *ir = y;

    int peak = 0;
    float pv = 0;
    for (int i = 0; i < MEAS_N; i++) if (fabsf(ir[i]) > pv) { pv = fabsf(ir[i]); peak = i; }
    r->delay_ms = (float)(peak - MEAS_PRE) * 1000.0f / MEAS_RATE;
    double ns = 0;                                /* the noise: 0.6 to 1.0 s after the peak */
    const int n0 = peak + MEAS_RATE * 6 / 10, n1 = peak + MEAS_RATE;
    for (int i = n0; i < n1; i++) { const float v = ir[i % MEAS_N]; ns += (double)v * v; }
    const float nrms = sqrtf((float)(ns / (n1 - n0)));
    r->snr_db = nrms > 0 ? 20 * log10f(pv / nrms) : 200;
    for (int i = 0; i < MEAS_IR_N; i++) r->ir[i] = ir[((peak - MEAS_IR_PRE + i) % MEAS_N + MEAS_N) % MEAS_N];
    {                                             /* reverberation time: 1 s from the peak */
        float *seg = (float *)BIG_ALLOC(sizeof(float) * MEAS_RT_LEN);
        if (seg) {
            for (int i = 0; i < MEAS_RT_LEN; i++) seg[i] = ir[(peak + i) % MEAS_N];
            meas_rt(seg, MEAS_RT_LEN, r->rt);
            BIG_FREE(seg);
        } else for (int b = 0; b < MEAS_RT_BANDS; b++) r->rt[b] = 0;
    }

    z = BIG_ALLOC(sizeof(cpx_t) * (SPEC_N / 2 + 1));
    pw = BIG_ALLOC(sizeof(float) * SPEC_N / 2);
    if (!z || !pw) goto out;
    window_spec(S, z, pw, ir, peak - WIN_PRE, WIN_PRE + WIN_LEN, WIN_PRE, yield);
    for (int i = 0; i < MEAS_PTS; i++) r->resp[i] = db(uncal(power_at(pw, MEAS_HZ(i)), MEAS_HZ(i)));

    const float L = sweep_L() * MEAS_RATE;        /* (in samples) */
    static float thd_p[MEAS_PTS];
    for (int i = 0; i < MEAS_PTS; i++) thd_p[i] = 0;
    int len2 = 0;
    for (int k = 2; k <= 5; k++) {
        const float d = L * logf((float)k), dprev = L * logf((float)(k - 1));
        int len = (int)(0.8f * (d - dprev));
        if (len > MEAS_RATE / 4) len = MEAS_RATE / 4;
        if (k == 2) len2 = len;
        window_spec(S, z, pw, ir, peak - (int)lroundf(d) - H_PRE, H_PRE + len, H_PRE, yield);
        for (int i = 0; i < MEAS_PTS; i++) {
            const float g = (float)k * MEAS_HZ(i);
            const float p = g <= 20000.0f ? uncal(power_at(pw, g), g) : 0;   /* (a harmonic: the microphone at its own frequency) */
            if (g <= 20000.0f) thd_p[i] += p;
            if (k == 2) r->h2[i] = g <= 20000.0f ? db(p) : MEAS_NONE;
            if (k == 3) r->h3[i] = g <= 20000.0f ? db(p) : MEAS_NONE;
        }
    }
    for (int i = 0; i < MEAS_PTS; i++) r->thd[i] = 2 * MEAS_HZ(i) <= 20000.0f ? db(thd_p[i]) : MEAS_NONE;
    /* the noise floor, as the 2nd harmonic would read it: the same window, 0.6 s after the peak (where
     * there's nothing but noise), read at twice each frequency */
    window_spec(S, z, pw, ir, peak + MEAS_RATE * 6 / 10, H_PRE + len2, H_PRE, yield);
    for (int i = 0; i < MEAS_PTS; i++) {
        const float g = 2 * MEAS_HZ(i);
        r->noise[i] = g <= 20000.0f ? db(uncal(power_at(pw, g), g)) : MEAS_NONE;
    }
    ret = r->snr_db < 20 ? MEAS_QUIET : MEAS_OK;
out:
    cfft_free(F);
    cfft_free(S);
    BIG_FREE(Y);
    BIG_FREE(X);
    BIG_FREE(z);
    BIG_FREE(pw);
    return ret;
}

/* an octave band: two band-pass biquads (RBJ, 0 dB at the centre) in a row */
typedef struct { float b0, b2, a1, a2, x1, x2, y1, y2; } bq_t;
static void bq_bp(bq_t *q, float fc)
{
    const float w = 2 * (float)M_PI * fc / MEAS_RATE, al = sinf(w) / (2 * 1.414f), a0 = 1 + al;
    *q = (bq_t){ al / a0, -al / a0, -2 * cosf(w) / a0, (1 - al) / a0, 0, 0, 0, 0 };
}
static inline float bq_run(bq_t *q, float x)
{
    const float y = q->b0 * x + q->b2 * q->x2 - q->a1 * q->y1 - q->a2 * q->y2;
    q->x2 = q->x1; q->x1 = x; q->y2 = q->y1; q->y1 = y;
    return y;
}

void meas_rt(const float *ir, int n, float *rt)
{
    for (int b = 0; b < MEAS_RT_BANDS; b++) rt[b] = 0;
    if (n > MEAS_RT_LEN) n = MEAS_RT_LEN;
    float *e = BIG_ALLOC(sizeof(float) * (size_t)n);     /* (192 KB: PSRAM, not the stack or internal RAM) */
    if (!e) return;
    const int blk = MEAS_RATE / 100;                     /* 10 ms blocks, to find where the decay meets the noise */
    for (int b = 0; b < MEAS_RT_BANDS; b++) {
        bq_t q1, q2;
        bq_bp(&q1, MEAS_RT_FC[b]);
        bq_bp(&q2, MEAS_RT_FC[b]);
        for (int i = 0; i < n; i++) { const float y = bq_run(&q2, bq_run(&q1, ir[i])); e[i] = y * y; }
        double ns = 0;                                    /* the noise: the last 30% */
        const int n0 = n * 7 / 10;
        for (int i = n0; i < n; i++) ns += e[i];
        const float noise = (float)(ns / (n - n0));
        int end = n0;                                     /* the decay's end: the first 10 ms within 3 dB of the noise */
        for (int s = 0; s + blk <= n0; s += blk) {
            double m = 0;
            for (int i = s; i < s + blk; i++) m += e[i];
            if (m / blk < 2 * noise) { end = s; break; }
        }
        double tot = 0;                                   /* Schroeder: what's left after each moment, less the noise */
        for (int i = end - 1; i >= 0; i--) { tot += e[i] - noise; e[i] = tot > 0 ? (float)tot : 0; }
        rt[b] = 0;
        if (end < blk || e[0] <= 0) continue;
        const float e0 = e[0], l5 = e0 * 0.316228f, l25 = e0 * 0.00316228f, l35 = e0 * 0.000316228f;
        int t5 = -1, t25 = -1, t35 = -1;
        for (int i = 0; i < end; i++) {
            if (t5 < 0 && e[i] <= l5) t5 = i;
            if (t25 < 0 && e[i] <= l25) t25 = i;
            if (e[i] <= l35) { t35 = i; break; }
        }
        if (t5 < 0 || t25 <= t5) continue;
        if (t35 > t25) t25 = t35;                         /* (T30 where it falls far enough: steadier) */
        double sx = 0, sy = 0, sxx = 0, sxy = 0;          /* the best straight line through it, -5 to -25 (or -35) dB */
        int c = 0;
        for (int i = t5; i <= t25; i += 8) {
            const double x = (double)i / MEAS_RATE, y = 10 * log10(e[i] / e0);
            sx += x; sy += y; sxx += x * x; sxy += x * y; c++;
        }
        const double slope = (c * sxy - sx * sy) / (c * sxx - sx * sx);   /* dB a second (negative) */
        if (slope < -1) rt[b] = (float)(-60.0 / slope);
    }
    BIG_FREE(e);
}

float meas_gate(const float *ir, float win_ms, float *resp)
{
    const int len = MEAS_IR_PRE + (int)lroundf(win_ms * (MEAS_RATE / 1000));
    if (len > MEAS_IR_N) return meas_gate(ir, (float)(MEAS_IR_N - MEAS_IR_PRE) / (MEAS_RATE / 1000), resp);
    cfft_t *S = cfft_new(SPEC_N);
    cpx_t *z = BIG_ALLOC(sizeof(cpx_t) * (SPEC_N / 2 + 1));
    float *pw = BIG_ALLOC(sizeof(float) * SPEC_N / 2);
    float lo = -1;
    if (S && z && pw) {
        window_spec_n(S, z, pw, ir, MEAS_IR_N, 0, len, MEAS_IR_PRE, NULL);
        for (int i = 0; i < MEAS_PTS; i++) resp[i] = db(uncal(power_at(pw, MEAS_HZ(i)), MEAS_HZ(i)));
        lo = 1000.0f / win_ms;
    }
    cfft_free(S);
    BIG_FREE(z);
    BIG_FREE(pw);
    return lo;
}

float meas_first_reflection(const float *ir)
{
    /* the direct sound's own tail is smooth (a woofer's ringing); a reflection is a sharp copy of the
     * direct sound. So: the difference from sample to sample (the high frequencies), and the first
     * place from 1 ms after the peak where it comes within 20 dB of its value at the peak. */
    float pk = 0;
    for (int i = MEAS_IR_PRE - 4; i <= MEAS_IR_PRE + 4; i++) { const float d = fabsf(ir[i] - ir[i - 1]); if (d > pk) pk = d; }
    const int from = MEAS_IR_PRE + MEAS_RATE / 1000, to = MEAS_IR_PRE + MEAS_RATE / 20;   /* 1 to 50 ms */
    for (int i = from; i < to; i++) if (fabsf(ir[i] - ir[i - 1]) > 0.1f * pk) return (float)(i - MEAS_IR_PRE) * 1000.0f / MEAS_RATE;
    return 0;
}

void meas_smooth(const float *in, float *out, float oct)
{
    /* the points are 10 octaves / (MEAS_PTS - 1) apart: a fraction of an octave is so many each side */
    const int w = oct > 0 ? (int)lroundf(oct * 0.5f * (MEAS_PTS - 1) / 9.9658f) : 0;
    static float lin[MEAS_PTS];
    for (int i = 0; i < MEAS_PTS; i++) lin[i] = in[i] > MEAS_NONE ? powf(10, in[i] / 10) : -1;
    for (int i = 0; i < MEAS_PTS; i++) {
        if (lin[i] < 0 || w == 0) { out[i] = in[i]; continue; }
        float s = 0;
        int c = 0;
        for (int j = i - w; j <= i + w; j++) if (j >= 0 && j < MEAS_PTS && lin[j] >= 0) { s += lin[j]; c++; }
        out[i] = s > 1e-20f ? 10 * log10f(s / (float)c) : MEAS_NONE;
    }
}
