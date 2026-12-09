/*
 * SPDX-FileCopyrightText: 2026 S. Rae
 * SPDX-License-Identifier: Apache-2.0
 */
/* The signal generator: see gen.h. */
#include "gen.h"
#include <math.h>
#include <string.h>
#include <stdint.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* Paul Kellet's pink filter, fed uniform noise (-1..1): its output's RMS, measured over 40 s (its peaks reach 5x that) */
#define PINK_RMS 1.77566f

static int s_rate = 48000;
static gen_cfg_t s_want = { false, GEN_PINK, 1000.0f, -30.0f, GEN_BOTH };
static volatile unsigned s_want_seq;             /* bumped by gen_set */
static unsigned s_seen = ~0u;
static gen_cfg_t s_cur;                          /* what's playing */
static float s_gain, s_target;                   /* now and wanted: the signal's scale */
static float s_ph, s_dph;                        /* the sine */
static unsigned s_rng = 22222;
static float s_p[7];                             /* the pink filter */
static float s_step;                             /* the gain's step per sample: the change over 20 ms */
static const float *volatile s_pbuf;             /* a buffer being played (gen_play), or NULL */
static volatile int s_pn, s_ppos, s_pout;

void gen_play(const float *buf, int n, int out)
{
    s_pn = n; s_ppos = 0; s_pout = out;
    __sync_synchronize();
    s_pbuf = buf;
}
int gen_play_pos(void) { return s_ppos; }
void gen_play_stop(void) { s_pbuf = NULL; }

static void aim(float t)                          /* a new target, reached in 20 ms */
{
    s_target = t;
    s_step = fabsf(t - s_gain) / (0.02f * (float)s_rate);
}

void gen_init(int rate) { s_rate = rate; }

void gen_set(const gen_cfg_t *c)
{
    s_want = *c;
    if (s_want.hz < 10) s_want.hz = 10;
    if (s_want.hz > 0.45f * (float)s_rate) s_want.hz = 0.45f * (float)s_rate;
    if (s_want.db > 0) s_want.db = 0;
    if (s_want.kind != GEN_SINE && s_want.db > GEN_NOISE_MAX_DB) s_want.db = GEN_NOISE_MAX_DB;
    s_want_seq++;
}
void gen_get(gen_cfg_t *c) { *c = s_want; }

static inline float uni(void)                    /* -1..1 */
{
    s_rng ^= s_rng << 13; s_rng ^= s_rng >> 17; s_rng ^= s_rng << 5;
    return (float)(int32_t)s_rng * (1.0f / 2147483648.0f);
}

static float scale_of(const gen_cfg_t *c)        /* sample scale for the level */
{
    if (!c->on) return 0;
    const float a = powf(10, c->db / 20);        /* the sine's peak */
    if (c->kind == GEN_SINE) return a;
    const float rms = a * 0.70710678f;           /* a sine's RMS at that level */
    return c->kind == GEN_WHITE ? rms * 1.7320508f : rms / PINK_RMS;
}

void gen_render(float *l, float *r, float *mono, int n)
{
    const float *pb = s_pbuf;
    if (pb) {                                    /* a measurement's sweep */
        int p = s_ppos;
        const int out = s_pout;
        for (int i = 0; i < n; i++, p++) {
            const float v = p < s_pn ? pb[p] : 0;
            mono[i] = v;
            l[i] = out & GEN_LEFT ? v : 0;
            r[i] = out & GEN_RIGHT ? v : 0;
        }
        s_ppos = p;
        return;
    }
    if (s_seen != s_want_seq) {                  /* something new */
        s_seen = s_want_seq;
        const gen_cfg_t w = s_want;
        if (w.kind != s_cur.kind && s_gain > 0) {
            if (s_target != 0) aim(0);           /* fade the old kind out first (then come back here) */
            s_seen--;
        } else {
            if (w.kind != s_cur.kind) memset(s_p, 0, sizeof(s_p));
            s_cur = w;
            aim(scale_of(&w));
            s_dph = 2 * (float)M_PI * w.hz / (float)s_rate;
        }
    }
    const float step = s_step;
    for (int i = 0; i < n; i++) {
        if (s_gain < s_target) { s_gain += step; if (s_gain > s_target) s_gain = s_target; }
        else if (s_gain > s_target) { s_gain -= step; if (s_gain < s_target) s_gain = s_target; }
        float v = 0;
        if (s_gain > 0) {
            if (s_cur.kind == GEN_SINE) {
                v = sinf(s_ph);
                s_ph += s_dph;
                if (s_ph >= 2 * (float)M_PI) s_ph -= 2 * (float)M_PI;
            } else {
                const float w = uni();
                if (s_cur.kind == GEN_WHITE) v = w;
                else {
                    s_p[0] = 0.99886f * s_p[0] + w * 0.0555179f; s_p[1] = 0.99332f * s_p[1] + w * 0.0750759f;
                    s_p[2] = 0.96900f * s_p[2] + w * 0.1538520f; s_p[3] = 0.86650f * s_p[3] + w * 0.3104856f;
                    s_p[4] = 0.55000f * s_p[4] + w * 0.5329522f; s_p[5] = -0.7616f * s_p[5] - w * 0.0168980f;
                    v = s_p[0] + s_p[1] + s_p[2] + s_p[3] + s_p[4] + s_p[5] + s_p[6] + w * 0.5362f;
                    s_p[6] = w * 0.115926f;
                }
            }
            v *= s_gain;
            v = v > 1 ? 1 : v < -1 ? -1 : v;
        }
        mono[i] = v;
        l[i] = s_cur.out & GEN_LEFT ? v : 0;
        r[i] = s_cur.out & GEN_RIGHT ? v : 0;
    }
}
