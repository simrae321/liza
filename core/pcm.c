/* A microphone's samples to mono float: see pcm.h. (24-bit in 4 bytes: in the top 3, as USB audio has it.) */
#include "pcm.h"

int pcm_to_float(const uint8_t *pcm, int bytes, int sb, int ch, float *out, int cap)
{
    const int fsize = sb * ch;
    int n = 0;
    for (int i = 0; i + fsize <= bytes && n < cap; i += fsize) {
        float x = 0;
        for (int c = 0; c < ch; c++) {
            const uint8_t *p = pcm + i + c * sb;
            int32_t v;
            if (sb == 2) v = (int16_t)(p[0] | p[1] << 8) * 65536;
            else if (sb == 3) v = (int32_t)((uint32_t)p[0] << 8 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 24);
            else if (sb >= 4) v = (int32_t)((uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24);
            else v = (int32_t)(p[0] - 128) << 24;
            x += (float)v * (1.0f / 2147483648.0f);
        }
        out[n++] = x / (float)ch;
    }
    return n;
}
