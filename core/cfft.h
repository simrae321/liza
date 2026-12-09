/*
 * SPDX-FileCopyrightText: 2026 S. Rae
 * SPDX-License-Identifier: Apache-2.0
 */
/* A complex FFT, in place, radix 2, float, for the measurements (up to 2^18 points). */
#pragma once
#include <stdbool.h>

typedef struct { float re, im; } cpx_t;
typedef struct cfft cfft_t;

cfft_t *cfft_new(int n);                /* n a power of 2; its twiddles (n/2 complex) in PSRAM */
void cfft_free(cfft_t *f);
/* forward (e^-j) or inverse (e^+j, scaled by 1/n); yield (if any) is called between stages */
void cfft_run(cfft_t *f, cpx_t *a, bool inverse, void (*yield)(void));
/* the same for m points (m a power of 2, at most n), with the n-point twiddles */
void cfft_run_m(cfft_t *f, cpx_t *a, int m, bool inverse, void (*yield)(void));
/* e^(-j 2 pi k / n), k < n/2 */
const cpx_t *cfft_twiddles(const cfft_t *f);
