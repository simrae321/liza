/* A USB microphone's samples (little-endian PCM, 1 to 4 bytes, any channels) to mono float. Plain C. */
#pragma once
#include <stdint.h>

/* Returns the frames written to out (at most cap). */
int pcm_to_float(const uint8_t *pcm, int bytes, int sample_bytes, int channels, float *out, int cap);
