/* A real FFT: see fft.h. The n real samples are taken as n/2 complex ones (even and odd samples),
 * transformed by an iterative radix-2 FFT, and the two halves separated again: half the work of a
 * complex FFT of n. */
#include "fft.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

#ifdef ESP_PLATFORM
#include "esp_heap_caps.h"
#define FFT_ALLOC(n) heap_caps_malloc((n), MALLOC_CAP_SPIRAM)
#else
#define FFT_ALLOC(n) malloc(n)
#endif

struct fft_s {
    int n, m;                           /* real samples; complex points (n/2) */
    float *z;                           /* m complex, interleaved */
    float *tw;                          /* the m-point FFT's twiddles: m/2 complex */
    float *wr;                          /* the separation's: e^(-2 pi i k / n), k < m: m complex */
    int *rev;                           /* bit reversal of 0 .. m-1 */
};

fft_t *fft_new(int n)
{
    if (n < 8 || (n & (n - 1))) return NULL;
    fft_t *f = calloc(1, sizeof(fft_t));
    if (!f) return NULL;
    f->n = n;
    f->m = n / 2;
    const int m = f->m;
    f->z = FFT_ALLOC(sizeof(float) * 2 * (size_t)m);
    f->tw = FFT_ALLOC(sizeof(float) * (size_t)m);
    f->wr = FFT_ALLOC(sizeof(float) * 2 * (size_t)m);
    f->rev = FFT_ALLOC(sizeof(int) * (size_t)m);
    if (!f->z || !f->tw || !f->wr || !f->rev) { fft_free(f); return NULL; }
    for (int k = 0; k < m / 2; k++) {   /* (made in double once; used in float) */
        f->tw[2 * k] = (float)cos(2 * M_PI * k / m);
        f->tw[2 * k + 1] = (float)-sin(2 * M_PI * k / m);
    }
    for (int k = 0; k < m; k++) {
        f->wr[2 * k] = (float)cos(2 * M_PI * k / n);
        f->wr[2 * k + 1] = (float)-sin(2 * M_PI * k / n);
    }
    int bits = 0;
    while ((1 << bits) < m) bits++;
    for (int k = 0; k < m; k++) {
        int r = 0;
        for (int b = 0; b < bits; b++) if (k & (1 << b)) r |= 1 << (bits - 1 - b);
        f->rev[k] = r;
    }
    return f;
}

void fft_free(fft_t *f)
{
    if (!f) return;
    free(f->z); free(f->tw); free(f->wr); free(f->rev);
    free(f);
}

void fft_power(fft_t *f, const float *x, float *pow)
{
    const int m = f->m;
    float *z = f->z;
    for (int k = 0; k < m; k++) {       /* even and odd samples as one complex point, in bit-reversed order */
        const int r = f->rev[k];
        z[2 * r] = x[2 * k];
        z[2 * r + 1] = x[2 * k + 1];
    }
    for (int len = 2; len <= m; len <<= 1) {   /* the butterflies */
        const int half = len >> 1, step = m / len;
        for (int s = 0; s < m; s += len)
            for (int j = 0; j < half; j++) {
                const float wr = f->tw[2 * j * step], wi = f->tw[2 * j * step + 1];
                float *a = z + 2 * (s + j), *b = z + 2 * (s + j + half);
                const float tr = b[0] * wr - b[1] * wi, ti = b[0] * wi + b[1] * wr;
                b[0] = a[0] - tr; b[1] = a[1] - ti;
                a[0] += tr; a[1] += ti;
            }
    }
    /* the two halves apart: X[k] = E[k] + W^k O[k], with E and O from Z[k] and conj(Z[m - k]) */
    pow[0] = (z[0] + z[1]) * (z[0] + z[1]);
    pow[m] = (z[0] - z[1]) * (z[0] - z[1]);
    for (int k = 1; k < m; k++) {
        const float ar = z[2 * k], ai = z[2 * k + 1], br = z[2 * (m - k)], bi = -z[2 * (m - k) + 1];
        const float er = 0.5f * (ar + br), ei = 0.5f * (ai + bi);          /* E = (Z[k] + conj Z[m-k]) / 2 */
        const float dr = 0.5f * (ar - br), di = 0.5f * (ai - bi);          /* O = (Z[k] - conj Z[m-k]) / 2i */
        const float or_ = di, oi = -dr;
        const float wr = f->wr[2 * k], wi = f->wr[2 * k + 1];
        const float xr = er + or_ * wr - oi * wi, xi = ei + or_ * wi + oi * wr;
        pow[k] = xr * xr + xi * xi;
    }
}
