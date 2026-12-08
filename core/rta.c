/* Liza's analyser: see rta.h. */
#include "rta.h"
#include "fft.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

#ifdef ESP_PLATFORM
#include "esp_heap_caps.h"
#define RTA_ALLOC(n) heap_caps_malloc((n), MALLOC_CAP_SPIRAM)
#else
#define RTA_ALLOC(n) malloc(n)
#endif

const float RTA_FC[RTA_BANDS] = {
    20, 25, 31.5f, 40, 50, 63, 80, 100, 125, 160, 200, 250, 315, 400, 500, 630, 800,
    1000, 1250, 1600, 2000, 2500, 3150, 4000, 5000, 6300, 8000, 10000, 12500, 16000, 20000,
};

#define RING (2 * RTA_N)
static float *s_ring;                    /* the last RING samples (the feeding task writes, the analysis reads) */
static volatile unsigned s_wr;           /* samples written so far (its place: s_wr % RING) */
static unsigned s_done;                  /* ... up to where the last set was worked out */
static float *s_win, *s_x, *s_pow;       /* the Hann window; the windowed samples; the bins' power */
static fft_t *s_fft;
static int s_rate;
static float s_norm;                     /* bins' power to mean square, against a full-scale sine's */
static int s_lo[RTA_BANDS], s_hi[RTA_BANDS];        /* each band's bins ... */
static float s_wlo[RTA_BANDS], s_whi[RTA_BANDS];    /* ... and the share of its edge bins inside it */
static float s_wt[3][RTA_BANDS];         /* the weightings, as power */
static volatile int s_resp = RTA_FAST, s_weight = RTA_FLAT;
static volatile bool s_clear;
static float s_smooth[RTA_BANDS];        /* (power, smoothed) */
static float s_pk[RTA_BANDS], s_pk_age[RTA_BANDS];
static rta_view_t s_view;
static volatile unsigned s_vseq;         /* even: the view is whole; odd: being written */

float rta_weight_db(float f, int w)
{
    if (w == RTA_FLAT || f <= 0) return 0;
    const double f2 = (double)f * f, c1 = 20.598997 * 20.598997, c4 = 12194.217 * 12194.217;
    if (w == RTA_C) {
        const double rc = c4 * f2 / ((f2 + c1) * (f2 + c4));
        return (float)(20 * log10(rc) + 0.0619);
    }
    const double c2 = 107.65265 * 107.65265, c3 = 737.86223 * 737.86223;
    const double ra = c4 * f2 * f2 / ((f2 + c1) * sqrt((f2 + c2) * (f2 + c3)) * (f2 + c4));
    return (float)(20 * log10(ra) + 2.0000);
}

bool rta_init(int rate)
{
    s_rate = rate;
    if (!s_fft) {
        s_fft = fft_new(RTA_N);
        s_ring = RTA_ALLOC(sizeof(float) * RING);
        s_win = RTA_ALLOC(sizeof(float) * RTA_N);
        s_x = RTA_ALLOC(sizeof(float) * RTA_N);
        s_pow = RTA_ALLOC(sizeof(float) * (RTA_N / 2 + 1));
        if (!s_fft || !s_ring || !s_win || !s_x || !s_pow) return false;
        double sw2 = 0;
        for (int i = 0; i < RTA_N; i++) {
            s_win[i] = (float)(0.5 - 0.5 * cos(2 * M_PI * i / RTA_N));
            sw2 += (double)s_win[i] * s_win[i];
        }
        /* Parseval: the mean square is 2 * sum |X|^2 / (N * sum w^2) over the half spectrum; a full-scale
         * sine's is 1/2, so dividing by that makes it 0 dB. */
        s_norm = (float)(2.0 / (RTA_N * sw2) / 0.5);
    }
    memset(s_ring, 0, sizeof(float) * RING);
    s_wr = 0;
    s_done = 0;
    const double bin = (double)rate / RTA_N;
    for (int b = 0; b < RTA_BANDS; b++) {               /* each band's edges, in bins (a bin's span: k -/+ 1/2) */
        const double lo = RTA_FC[b] * pow(2, -1.0 / 6) / bin, hi = RTA_FC[b] * pow(2, 1.0 / 6) / bin;
        int kl = (int)floor(lo + 0.5), kh = (int)floor(hi + 0.5);
        if (kh > RTA_N / 2) kh = RTA_N / 2;
        s_lo[b] = kl; s_hi[b] = kh;
        s_wlo[b] = (float)(kl + 0.5 - lo);              /* the part of bin kl above the lower edge */
        s_whi[b] = (float)(hi - (kh - 0.5));            /* the part of bin kh below the upper edge */
        if (kl == kh) { s_wlo[b] = (float)(hi - lo); s_whi[b] = 0; }
        for (int w = 0; w < 3; w++) s_wt[w][b] = powf(10, rta_weight_db(RTA_FC[b], w) / 10);
        s_smooth[b] = 0;
        s_pk[b] = RTA_FLOOR; s_pk_age[b] = 0;
    }
    return true;
}

void rta_feed(const float *x, int n)
{
    if (!s_ring) return;
    unsigned w = s_wr;
    for (int i = 0; i < n; i++) s_ring[(w + (unsigned)i) % RING] = x[i];
    __sync_synchronize();
    s_wr = w + (unsigned)n;
}

void rta_settings(int response, int weighting) { s_resp = response; s_weight = weighting; }
void rta_hold_clear(void) { s_clear = true; }

static float db(float p) { return p > 1e-12f ? 10 * log10f(p) : RTA_FLOOR; }

bool rta_step(void)
{
    if (!s_fft) return false;
    const unsigned w = s_wr;
    if (w - s_done < RTA_HOP) return false;
    if (w - s_done > RING - RTA_N) s_done = w - RTA_HOP;   /* (fallen behind: catch up to the newest) */
    s_done += RTA_HOP;
    const unsigned end = s_done;                         /* the window: the RTA_N samples before 'end' */
    for (int i = 0; i < RTA_N; i++) s_x[i] = s_ring[(end - RTA_N + (unsigned)i) % RING] * s_win[i];
    fft_power(s_fft, s_x, s_pow);
    const float dt = (float)RTA_HOP / (float)s_rate;
    const float a = 1 - expf(-dt / (s_resp == RTA_SLOW ? 1.0f : 0.125f));
    static int last_weight = -1;                         /* a new weighting: the old levels and peaks don't count */
    if (s_weight != last_weight) { last_weight = s_weight; s_clear = true; for (int b = 0; b < RTA_BANDS; b++) s_smooth[b] = 0; }
    if (s_clear) { s_clear = false; for (int b = 0; b < RTA_BANDS; b++) { s_pk[b] = RTA_FLOOR; s_pk_age[b] = 0; } }
    rta_view_t v;
    double total = 0;
    for (int b = 0; b < RTA_BANDS; b++) {
        float p = 0;
        if (s_lo[b] <= RTA_N / 2 && s_hi[b] >= 0) {
            if (s_lo[b] == s_hi[b]) p = s_pow[s_lo[b]] * s_wlo[b];
            else {
                p = s_pow[s_lo[b]] * s_wlo[b] + s_pow[s_hi[b]] * s_whi[b];
                for (int k = s_lo[b] + 1; k < s_hi[b]; k++) p += s_pow[k];
            }
        }
        p *= s_norm * s_wt[s_weight][b];
        if (RTA_FC[b] * powf(2, 1.0f / 6) > s_rate / 2.0f) p = 0;   /* (above the microphone's range) */
        s_smooth[b] += a * (p - s_smooth[b]);
        total += s_smooth[b];
        const float l = db(s_smooth[b]);
        v.level[b] = l;
        if (l >= s_pk[b]) { s_pk[b] = l; s_pk_age[b] = 0; }     /* the hold: 2 s, then down 20 dB a second */
        else if ((s_pk_age[b] += dt) > 2.0f) s_pk[b] = fmaxf(l, s_pk[b] - 20 * dt);
        v.peak[b] = s_pk[b];
    }
    v.total = db((float)total);
    s_vseq++;                                            /* (odd: being written) */
    __sync_synchronize();
    v.seq = s_view.seq + 1;
    s_view = v;
    __sync_synchronize();
    s_vseq++;
    return true;
}

void rta_view(rta_view_t *out)
{
    for (int tries = 0; tries < 100; tries++) {
        const unsigned a = s_vseq;
        __sync_synchronize();
        *out = s_view;
        __sync_synchronize();
        if (!(a & 1) && a == s_vseq) return;
    }
}
