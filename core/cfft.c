/*
 * SPDX-FileCopyrightText: 2026 S. Rae
 * SPDX-License-Identifier: Apache-2.0
 */
/* A complex FFT: see cfft.h. */
#include "cfft.h"
#include <math.h>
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

struct cfft { int n; cpx_t *tw; };

cfft_t *cfft_new(int n)
{
    cfft_t *f = malloc(sizeof(*f));
    if (!f) return NULL;
    f->n = n;
    f->tw = BIG_ALLOC(sizeof(cpx_t) * (size_t)(n / 2));
    if (!f->tw) { free(f); return NULL; }
    for (int k = 0; k < n / 2; k++) {              /* e^(-j 2 pi k / n) (float: the P4 has no double FPU) */
        const float a = 2 * (float)M_PI * ((float)k / (float)n);
        f->tw[k].re = cosf(a);
        f->tw[k].im = -sinf(a);
    }
    return f;
}

void cfft_free(cfft_t *f)
{
    if (!f) return;
    BIG_FREE(f->tw);
    free(f);
}

const cpx_t *cfft_twiddles(const cfft_t *f) { return f->tw; }

void cfft_run(cfft_t *f, cpx_t *a, bool inverse, void (*yield)(void)) { cfft_run_m(f, a, f->n, inverse, yield); }

void cfft_run_m(cfft_t *f, cpx_t *a, int m, bool inverse, void (*yield)(void))
{
    const int n = m;
    for (int i = 1, j = 0; i < n; i++) {            /* bit reversal */
        int bit = n >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) { cpx_t t = a[i]; a[i] = a[j]; a[j] = t; }
    }
    const float sg = inverse ? -1.0f : 1.0f;
    for (int len = 2; len <= n; len <<= 1) {
        const int half = len >> 1, step = f->n / len;
        for (int i = 0; i < n; i += len) {
            for (int k = 0; k < half; k++) {
                const float wr = f->tw[k * step].re, wi = sg * f->tw[k * step].im;
                cpx_t *u = &a[i + k], *v = &a[i + k + half];
                const float tr = v->re * wr - v->im * wi, ti = v->re * wi + v->im * wr;
                v->re = u->re - tr; v->im = u->im - ti;
                u->re += tr; u->im += ti;
            }
        }
        if (yield) yield();
    }
    if (inverse) { const float s = 1.0f / (float)n; for (int i = 0; i < n; i++) { a[i].re *= s; a[i].im *= s; } }
}
