/*
 * SPDX-FileCopyrightText: 2026 S. Rae
 * SPDX-License-Identifier: Apache-2.0
 */
/* Production testing: see ptest.h. */
#include "ptest.h"
#include <stdio.h>
#include <string.h>
#include <stdint.h>
#include <math.h>

void ptest_defaults(ptest_t *t)
{
    memset(t, 0, sizeof(*t));
    snprintf(t->product, sizeof(t->product), "Speaker");
    t->nstd = 3;
    t->level_db = -20;
    t->out = 3;
    t->win_ms = 0;                                  /* Auto */
    t->smooth_oct = 1.0f / 6;
    t->f_lo = 100; t->f_hi = 10000; t->tol_db = 3;
    t->s_lo = 315; t->s_hi = 3150; t->s_tol_db = 2;
    t->pol_on = true;
    t->p_lo = 80; t->p_hi = 400;
    t->pol_have = false;
    t->pol_worst = 1;
    for (int i = 0; i < MEAS_PTS; i++) { t->ref[i] = MEAS_NONE; t->spread[i] = 0; }
}

bool ptest_curve(const ptest_t *t, const meas_result_t *r, float *curve)
{
    static float raw[MEAS_PTS];
    float w = t->win_ms;
    if (w <= 0) {                                   /* Auto: a quarter of a ms before the first reflection */
        const float fr = meas_first_reflection(r->ir);
        w = fr > 0 ? fmaxf(0.5f, fr - 0.25f) : 50;
    }
    if (w >= 500) memcpy(raw, r->resp, sizeof(raw));
    else if (meas_gate(r->ir, w, raw) < 0) return false;
    meas_smooth(raw, curve, t->smooth_oct);
    return true;
}

static int idx_of(float hz) { int i = (int)lroundf((MEAS_PTS - 1) * log10f(hz / 20.0f) / 3.0f); return i < 0 ? 0 : i >= MEAS_PTS ? MEAS_PTS - 1 : i; }

float ptest_sens(const ptest_t *t, const float *curve)
{
    double s = 0;
    int n = 0;
    for (int i = idx_of(t->s_lo); i <= idx_of(t->s_hi); i++) if (curve[i] > MEAS_NONE) { s += curve[i]; n++; }
    return n ? (float)(s / n) : MEAS_NONE;
}

void ptest_build(ptest_t *t, const float *const *curves, int n)
{
    for (int i = 0; i < MEAS_PTS; i++) {
        double s = 0;
        int c = 0;
        for (int k = 0; k < n; k++) if (curves[k][i] > MEAS_NONE) { s += curves[k][i]; c++; }
        t->ref[i] = c == n && n > 0 ? (float)(s / c) : MEAS_NONE;
        float sp = 0;
        if (t->ref[i] > MEAS_NONE) for (int k = 0; k < n; k++) sp = fmaxf(sp, fabsf(curves[k][i] - t->ref[i]));
        t->spread[i] = sp;
    }
    t->ref_sens = ptest_sens(t, t->ref);
    t->have = n;
}

float ptest_spread_max(const ptest_t *t)
{
    float m = 0;
    for (int i = idx_of(t->f_lo); i <= idx_of(t->f_hi); i++) if (t->ref[i] > MEAS_NONE) m = fmaxf(m, t->spread[i]);
    return m;
}

/* the band: a 2nd-order high-pass at p_lo and low-pass at p_hi (RBJ, Q 0.707), forwards only (the
 * same for the standards and the units, so its own delay doesn't matter) */
typedef struct { float b0, b1, b2, a1, a2, x1, x2, y1, y2; } bq_t;
static void bq(bq_t *q, float fc, bool high)
{
    const float w = 2 * 3.14159265f * fc / MEAS_RATE, c = cosf(w), al = sinf(w) / (2 * 0.7071f), a0 = 1 + al;
    if (high) *q = (bq_t){ (1 + c) / 2 / a0, -(1 + c) / a0, (1 + c) / 2 / a0, -2 * c / a0, (1 - al) / a0, 0, 0, 0, 0 };
    else *q = (bq_t){ (1 - c) / 2 / a0, (1 - c) / a0, (1 - c) / 2 / a0, -2 * c / a0, (1 - al) / a0, 0, 0, 0, 0 };
}
static inline float bq_run(bq_t *q, float x)
{
    const float y = q->b0 * x + q->b1 * q->x1 + q->b2 * q->x2 - q->a1 * q->y1 - q->a2 * q->y2;
    q->x2 = q->x1; q->x1 = x; q->y2 = q->y1; q->y1 = y;
    return y;
}

void ptest_polband(const ptest_t *t, const meas_result_t *r, float *seg)
{
    bq_t h, l;
    bq(&h, t->p_lo, true);
    bq(&l, t->p_hi, false);
    const int start = MEAS_IR_PRE - PT_POL_PRE;          /* (1 ms before the arrival: the IR kept starts there) */
    for (int i = 0; i < start; i++) bq_run(&l, bq_run(&h, r->ir[i]));
    for (int i = 0; i < PT_POL_N; i++) seg[i] = bq_run(&l, bq_run(&h, r->ir[start + i]));
}

float ptest_pol_match(const ptest_t *t, const float *seg)
{
    /* the best of small shifts: up to 0.5 ms, and no more than a fifth of the band's top's period (so a
     * shift can't turn a reversed waveform into a matching one) */
    int maxlag = MEAS_RATE / 2000;
    const int lim = (int)(0.2f * MEAS_RATE / t->p_hi);
    if (lim < maxlag) maxlag = lim;
    double rr = 0;
    for (int i = 0; i < PT_POL_N; i++) rr += (double)t->pol_ref[i] * t->pol_ref[i];
    float best = 0;
    for (int lag = -maxlag; lag <= maxlag; lag++) {
        double su = 0, sx = 0;
        for (int i = 0; i < PT_POL_N; i++) {
            const int j = i + lag;
            const float u = j >= 0 && j < PT_POL_N ? seg[j] : 0;
            su += (double)u * u;
            sx += (double)u * t->pol_ref[i];
        }
        const float c = su > 0 && rr > 0 ? (float)(sx / sqrt(su * rr)) : 0;
        if (fabsf(c) > fabsf(best)) best = c;
    }
    return best;
}

void ptest_build_pol(ptest_t *t, const float *const *segs, int n)
{
    for (int i = 0; i < PT_POL_N; i++) {
        double s = 0;
        for (int k = 0; k < n; k++) s += segs[k][i];
        t->pol_ref[i] = n ? (float)(s / n) : 0;
    }
    t->pol_have = n > 0;
    t->pol_worst = 1;
    for (int k = 0; k < n; k++) { const float m = ptest_pol_match(t, segs[k]); if (m < t->pol_worst) t->pol_worst = m; }
}

static void fmt_hz(float hz, char *b, size_t n)
{
    if (hz >= 1000) snprintf(b, n, "%.1f kHz", (double)hz / 1000); else snprintf(b, n, "%.0f Hz", (double)hz);
}

void ptest_check(const ptest_t *t, const float *curve, const float *polseg, ptest_result_t *res)
{
    memset(res, 0, sizeof(*res));
    res->pol_ok = true;
    if (t->pol_on && t->pol_have && polseg) {
        res->pol_checked = true;
        res->pol_r = ptest_pol_match(t, polseg);
        res->pol_ok = res->pol_r >= PT_POL_OK;
    }
    const float s = ptest_sens(t, curve);
    res->sens_dev = s > MEAS_NONE && t->ref_sens > MEAS_NONE ? s - t->ref_sens : 0;
    res->sens_ok = s > MEAS_NONE && fabsf(res->sens_dev) <= t->s_tol_db;
    res->resp_ok = true;
    float worst = 0;
    for (int i = idx_of(t->f_lo); i <= idx_of(t->f_hi); i++) {
        if (t->ref[i] <= MEAS_NONE || curve[i] <= MEAS_NONE) continue;
        const float d = curve[i] - res->sens_dev - t->ref[i];
        if (fabsf(d) > fabsf(worst)) { worst = d; res->worst_hz = MEAS_HZ(i); }
        if (fabsf(d) > t->tol_db) {
            if (res->resp_ok) res->bad_lo = MEAS_HZ(i);
            res->bad_hi = MEAS_HZ(i);
            res->resp_ok = false;
        }
    }
    res->worst_dev = worst;
    res->pass = res->sens_ok && res->resp_ok && res->pol_ok;
    char a[24], b[24], c[24];
    if (!res->pol_ok && res->pol_r <= -PT_POL_OK)
        snprintf(res->why, sizeof(res->why), "Woofer polarity reversed (match %+.2f)", (double)res->pol_r);
    else if (!res->pol_ok)
        snprintf(res->why, sizeof(res->why), "Woofer polarity unclear (match %+.2f): measure it again", (double)res->pol_r);
    else if (!res->sens_ok)
        snprintf(res->why, sizeof(res->why), "Sensitivity %.1f dB %s (limit +-%.1f)", (double)fabsf(res->sens_dev),
                 res->sens_dev < 0 ? "low" : "high", (double)t->s_tol_db);
    else if (!res->resp_ok) {
        fmt_hz(res->worst_hz, a, sizeof(a)); fmt_hz(res->bad_lo, b, sizeof(b)); fmt_hz(res->bad_hi, c, sizeof(c));
        snprintf(res->why, sizeof(res->why), "Response %.1f dB %s at %s (out of limits %s to %s); sensitivity %+.1f dB",
                 (double)fabsf(worst), worst < 0 ? "low" : "high", a, b, c, (double)res->sens_dev);
    } else if (res->pol_checked)
        snprintf(res->why, sizeof(res->why), "Sensitivity %+.1f dB (limit +-%.1f), response within %.1f dB (limit +-%.1f), woofer polarity %+.2f",
                 (double)res->sens_dev, (double)t->s_tol_db, (double)fabsf(worst), (double)t->tol_db, (double)res->pol_r);
    else snprintf(res->why, sizeof(res->why), "Sensitivity %+.1f dB (limit +-%.1f), response within %.1f dB (limit +-%.1f)",
                  (double)res->sens_dev, (double)t->s_tol_db, (double)fabsf(worst), (double)t->tol_db);
}

/* the test file: "LIZT", a version, then the structure's fields with their sizes (as the .lzm) */
static bool put(FILE *f, const char *tag, const void *p, uint32_t n)
{
    return fwrite(tag, 1, 4, f) == 4 && fwrite(&n, 4, 1, f) == 1 && fwrite(p, 1, n, f) == n;
}

bool ptest_save(const char *path, const ptest_t *t)
{
    char tmp[300];
    snprintf(tmp, sizeof(tmp), "%s.new", path);
    FILE *f = fopen(tmp, "wb");
    if (!f) return false;
    const uint32_t v = 1, pts = MEAS_PTS;
    const int32_t ints[4] = { t->nstd, t->level_db, t->out, t->have };
    const float fl[9] = { t->win_ms, t->smooth_oct, t->f_lo, t->f_hi, t->tol_db, t->s_lo, t->s_hi, t->s_tol_db, t->ref_sens };
    bool ok = fwrite("LIZT", 1, 4, f) == 4 && fwrite(&v, 4, 1, f) == 1 && put(f, "PROD", t->product, sizeof(t->product))
           && put(f, "INTS", ints, sizeof(ints)) && put(f, "FLTS", fl, sizeof(fl)) && put(f, "NPTS", &pts, 4)
           && put(f, "REF ", t->ref, sizeof(t->ref)) && put(f, "SPRD", t->spread, sizeof(t->spread));
    const float po[4] = { t->pol_on ? 1.0f : 0.0f, t->p_lo, t->p_hi, t->pol_worst };
    ok = ok && put(f, "POLO", po, sizeof(po));
    if (t->pol_have) ok = ok && put(f, "POLR", t->pol_ref, sizeof(t->pol_ref));
    ok = (fclose(f) == 0) && ok;
    if (!ok) { remove(tmp); return false; }
    remove(path);
    if (rename(tmp, path) != 0) { remove(tmp); return false; }
    return true;
}

bool ptest_load(const char *path, ptest_t *t)
{
    FILE *f = fopen(path, "rb");
    if (!f) return false;
    char m[4];
    uint32_t v;
    bool ok = fread(m, 1, 4, f) == 4 && !memcmp(m, "LIZT", 4) && fread(&v, 4, 1, f) == 1;
    ptest_defaults(t);
    t->pol_on = false;                              /* (a test from before polarity: off unless it says) */
    uint32_t pts = 0;
    static char buf[PT_POL_N * 4 > MEAS_PTS * 4 ? PT_POL_N * 4 : MEAS_PTS * 4];
    while (ok) {
        char tag[4];
        uint32_t n;
        if (fread(tag, 1, 4, f) != 4 || fread(&n, 4, 1, f) != 1) break;
        if (n > sizeof(buf) || fread(buf, 1, n, f) != n) { ok = false; break; }
        if (!memcmp(tag, "PROD", 4)) { memcpy(t->product, buf, n < sizeof(t->product) ? n : sizeof(t->product)); t->product[PT_TEXT - 1] = 0; }
        else if (!memcmp(tag, "INTS", 4) && n >= 16) { int32_t a[4]; memcpy(a, buf, 16); t->nstd = a[0]; t->level_db = a[1]; t->out = a[2]; t->have = a[3]; }
        else if (!memcmp(tag, "FLTS", 4) && n >= 36) {
            float a[9]; memcpy(a, buf, 36);
            t->win_ms = a[0]; t->smooth_oct = a[1]; t->f_lo = a[2]; t->f_hi = a[3]; t->tol_db = a[4];
            t->s_lo = a[5]; t->s_hi = a[6]; t->s_tol_db = a[7]; t->ref_sens = a[8];
        }
        else if (!memcmp(tag, "NPTS", 4) && n == 4) memcpy(&pts, buf, 4);
        else if (!memcmp(tag, "REF ", 4) && n == sizeof(t->ref) && pts == MEAS_PTS) memcpy(t->ref, buf, n);
        else if (!memcmp(tag, "SPRD", 4) && n == sizeof(t->spread) && pts == MEAS_PTS) memcpy(t->spread, buf, n);
        else if (!memcmp(tag, "POLO", 4) && n >= 16) { float a[4]; memcpy(a, buf, 16); t->pol_on = a[0] > 0.5f; t->p_lo = a[1]; t->p_hi = a[2]; t->pol_worst = a[3]; }
        else if (!memcmp(tag, "POLR", 4) && n == sizeof(t->pol_ref)) { memcpy(t->pol_ref, buf, n); t->pol_have = true; }
    }
    fclose(f);
    if (t->nstd < 1 || t->nstd > PT_MAX_STD) t->nstd = 1;
    return ok;
}

bool ptest_log(const char *path, const char *serial, bool retest, const ptest_result_t *res)
{
    FILE *f = fopen(path, "r");
    const bool fresh = f == NULL;
    if (f) fclose(f);
    f = fopen(path, "a");
    if (!f) return false;
    if (fresh) fprintf(f, "serial,result,sensitivity_dB,sensitivity_ok,worst_shape_dB,worst_at_Hz,outside_from_Hz,outside_to_Hz,reason,woofer_polarity,retest\n");
    char pol[16] = "";
    if (res->pol_checked) snprintf(pol, sizeof(pol), "%.2f", (double)res->pol_r);
    fprintf(f, "\"%s\",%s,%.2f,%s,%.2f,%.0f,%.0f,%.0f,\"%s\",%s,%s\n", serial, res->pass ? "PASS" : "FAIL", (double)res->sens_dev,
            res->sens_ok ? "yes" : "no", (double)res->worst_dev, (double)res->worst_hz, (double)res->bad_lo, (double)res->bad_hi, res->why, pol, retest ? "yes" : "");
    return fclose(f) == 0;
}

bool ptest_log_has(const char *path, const char *serial)
{
    FILE *f = fopen(path, "r");
    if (!f) return false;
    char line[300], want[80];
    snprintf(want, sizeof(want), "\"%s\",", serial);
    bool found = false;
    while (!found && fgets(line, sizeof(line), f)) found = !strncmp(line, want, strlen(want));
    fclose(f);
    return found;
}

int ptest_log_count(const char *path)
{
    FILE *f = fopen(path, "r");
    if (!f) return 0;
    int n = 0, c, prev = '\n';
    while ((c = fgetc(f)) != EOF) { if (c == '\n') n++; prev = c; }
    if (prev != '\n') n++;
    fclose(f);
    return n > 0 ? n - 1 : 0;                       /* (less the header) */
}
