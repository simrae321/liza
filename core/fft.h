/* A real FFT for Liza: the power in each frequency bin of n samples (n a power of 2), in single
 * precision (the P4 has a float unit, not a double one). Plain C. */
#pragma once
#include <stdbool.h>

typedef struct fft_s fft_t;
fft_t *fft_new(int n);                  /* NULL: no memory, or n not a power of 2 (>= 8) */
void fft_free(fft_t *f);
/* |X[k]|^2 for k = 0 .. n/2 (n/2 + 1 values) of the n real samples x (x is left as it was). */
void fft_power(fft_t *f, const float *x, float *pow);
