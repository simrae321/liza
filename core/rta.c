/* Liza's analyser: see rta.h. */
#include "rta.h"
#include "cal.h"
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

#define RING (2 * RTA_N_MAX)
static float *s_ring;                    /* the last RING samples (the feeding task writes, the analysis reads) */
static volatile unsigned s_wr;           /* samples written so far (its place: s_wr % RING) */
static unsigned s_done;                  /* ... up to where the last set was worked out */
static float *s_win, *s_x, *s_pow;       /* the Hann window; the windowed samples; the bins' power */
static fft_t *s_fft;
static int s_rate;
static int s_n, s_hop;                   /* in use */
static volatile int s_want_n = RTA_N_DEF, s_want_hop = RTA_HOP_DEF;
static float s_norm;                     /* bins' power to mean square, against a full-scale sine's */
static int s_lo[RTA_BANDS], s_hi[RTA_BANDS];        /* each band's bins ... */
static float s_wlo[RTA_BANDS], s_whi[RTA_BANDS];    /* ... and the share of its edge bins inside it */
static float s_wt[3][RTA_BANDS];         /* the weightings, as power */
static volatile int s_resp = RTA_FAST, s_weight = RTA_FLAT;
static volatile bool s_clear;
static float s_smooth[RTA_BANDS];        /* (power, smoothed) */
static float s_pk[RTA_BANDS], s_pk_age[RTA_BANDS];
static rta_view_t s_view;
/* the spectrogram: each row's bins (k0..k1: the loudest; k1 < 0: read between k0 and k0 + 1 at fr) */
static int s_rk0[RTA_ROWS], s_rk1[RTA_ROWS];
static float s_rfr[RTA_ROWS], s_rwt[3][RTA_ROWS];
static float s_peak_norm;                /* a bin's power to dB against a full-scale sine's peak bin */
static unsigned char (*s_spec)[RTA_ROWS];
/* the line: each point's bins (as the rows), its smoothed power, its peak, and the latest in dB for the screen */
static int *s_lk0, *s_lk1;                      /* (all in PSRAM: 41 KB) */
static float *s_lfr, *s_lwt[3];
static float *s_lsm, *s_lpk, *s_lpk_age, *s_ldb, *s_lpk_db;
static volatile unsigned s_lseq;
static volatile unsigned s_spec_wr;
static volatile unsigned s_vseq;         /* even: the view is whole; odd: being written */
/* the fine bands (1/6 or 1/12 octave): as the 31, at 1000 * 2^(k/res) Hz (all in PSRAM: 7 KB) */
static volatile int s_want_fres = 3;
static int s_fres = 3, s_fnb;            /* in use; how many */
static int *s_flo, *s_fhi;
static float *s_ffc, *s_fwlo, *s_fwhi, *s_fwt[3], *s_fsm, *s_fpk, *s_fpk_age, *s_fdb, *s_fpk_db;
static volatile unsigned s_fseq;
/* the visualiser's bars (rta_vis): bins k0..k1 each, levels with a quick fall, peak caps (PSRAM, 3 KB) */
static volatile int s_want_vnb;
static int s_vnb;
static int *s_vk0, *s_vk1;
static float *s_vlv, *s_vpk, *s_vpk_age, *s_vout, *s_vpout;
static volatile unsigned s_vseq2, s_vcount;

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

float rta_load_est(int n, int hop)
{
    int lg = 0;
    while ((1 << lg) < n) lg++;
    /* the FFT's n log n, and about 18000 of the same for each set's bands, rows and points (as counted
     * on the PC); 16384 every 2048 measured 22% on the P4 */
    return 0.22f * ((float)n * (float)lg + 18000.0f) / (16384.0f * 14.0f + 18000.0f) * (2048.0f / (float)hop);
}
bool rta_size_ok(int n, int hop)
{
    return (n == 4096 || n == 8192 || n == 16384) && hop >= 256 && hop <= n / 2 && (hop & (hop - 1)) == 0
           && rta_load_est(n, hop) < 0.5f;
}
void rta_size(int n, int hop)
{
    if (!rta_size_ok(n, hop)) { n = RTA_N_DEF; hop = RTA_HOP_DEF; }
    s_want_hop = hop;
    s_want_n = n;
}
int rta_n(void) { return s_n ? s_n : s_want_n; }
int rta_hop(void) { return s_hop ? s_hop : s_want_hop; }

static void fine_build(void)            /* the fine bands' centres, bins and weights, for the size and resolution in use */
{
    s_fres = s_want_fres;
    s_fnb = 0;
    if (s_fres != 6 && s_fres != 12) { s_fres = 3; return; }
    if (!s_ffc || !s_n) return;
    const double bin = (double)s_rate / s_n, half = pow(2, 0.5 / s_fres);
    const int k0 = (int)lround(s_fres * log2(0.02)), k1 = (int)lround(s_fres * log2(20.0));
    for (int k = k0; k <= k1 && s_fnb < RTA_FINE_MAX; k++) {
        const int b = s_fnb++;
        const double fc = 1000.0 * pow(2, (double)k / s_fres), lo = fc / half / bin, hi = fc * half / bin;
        int kl = (int)floor(lo + 0.5), kh = (int)floor(hi + 0.5);
        if (kh > s_n / 2) kh = s_n / 2;
        s_ffc[b] = (float)fc;
        s_flo[b] = kl; s_fhi[b] = kh;
        s_fwlo[b] = (float)(kl + 0.5 - lo);
        s_fwhi[b] = (float)(hi - (kh - 0.5));
        if (kl == kh) { s_fwlo[b] = (float)(hi - lo); s_fwhi[b] = 0; }
        if (fc * half > s_rate / 2.0) s_flo[b] = -1;     /* (above the microphone's range) */
        for (int w = 0; w < 3; w++) s_fwt[w][b] = powf(10, (rta_weight_db((float)fc, w) - cal_db((float)fc)) / 10);
        s_fsm[b] = 0; s_fpk[b] = RTA_FLOOR; s_fpk_age[b] = 0; s_fdb[b] = RTA_FLOOR; s_fpk_db[b] = RTA_FLOOR;
    }
}

/* the visualiser's bars for the size in use: from 30 Hz to 16 kHz, each wider than the last by a ratio r
 * but at least a bin wider (so the lowest are a bin each), r found so the last ends at 16 kHz */
static void vis_build(void)
{
    s_vnb = s_want_vnb;
    if (s_vnb > RTA_VIS_MAX) s_vnb = RTA_VIS_MAX;
    if (s_vnb <= 0 || !s_vk0 || !s_n) { s_vnb = 0; return; }
    const double bin = (double)s_rate / s_n;
    double f1 = 16000 / bin, lo = 1.0001, hi = 2.0;
    const double f0 = 30 / bin;
    if (f1 > s_n / 2 - 1) f1 = s_n / 2 - 1;
    for (int it = 0; it < 60; it++) {
        const double r = (lo + hi) / 2;
        double e = f0;
        for (int k = 0; k < s_vnb; k++) e = fmax(e + 1, e * r);
        if (e > f1) hi = r; else lo = r;
    }
    double e = f0;
    for (int k = 0; k < s_vnb; k++) {
        const double e1 = fmax(e + 1, e * lo);
        s_vk0[k] = (int)ceil(e);
        s_vk1[k] = (int)ceil(e1) - 1;
        if (s_vk1[k] < s_vk0[k]) s_vk1[k] = s_vk0[k];
        if (s_vk1[k] > s_n / 2) s_vk1[k] = s_n / 2;
        if (s_vk0[k] > s_vk1[k]) s_vk0[k] = s_vk1[k];
        s_vlv[k] = s_vpk[k] = RTA_FLOOR; s_vpk_age[k] = 0;
        e = e1;
    }
}

/* for the size wanted: its FFT, window and scaling; then (with the rate) each band's, row's and point's bins */
static bool set_size(void)
{
    const int n = s_want_n;
    if (n != s_n || !s_fft) {
        fft_t *f = fft_new(n);                           /* (the new one first: if no memory, the old one stays) */
        if (!f) return false;
        fft_free(s_fft);
        s_fft = f;
        s_n = n;
        double sw2 = 0, cg = 0;
        for (int i = 0; i < n; i++) {
            s_win[i] = 0.5f - 0.5f * cosf(2 * (float)M_PI * (float)i / (float)n);
            sw2 += (double)s_win[i] * s_win[i];
            cg += s_win[i];
        }
        /* Parseval: the mean square is 2 * sum |X|^2 / (N * sum w^2) over the half spectrum; a full-scale
         * sine's is 1/2, so dividing by that makes it 0 dB. A sine's peak bin is (A/2 * sum w)^2. */
        s_norm = (float)(2.0 / (n * sw2) / 0.5);
        s_peak_norm = (float)(1.0 / ((0.5 * cg) * (0.5 * cg)));
    }
    s_hop = s_want_hop;
    const int rate = s_rate;
    const double bin = (double)rate / n;
    for (int r = 0; r < RTA_ROWS; r++) {                /* the spectrogram's rows */
        const double fc = 20.0 * pow(1000.0, (double)r / (RTA_ROWS - 1)), half = pow(1000.0, 0.5 / (RTA_ROWS - 1));
        const double lo = fc / half / bin, hi = fc * half / bin;
        if (hi - lo >= 1.0) {                           /* several bins: the loudest */
            s_rk0[r] = (int)floor(lo + 0.5);
            s_rk1[r] = (int)floor(hi + 0.5);
            if (s_rk1[r] > n / 2) s_rk1[r] = n / 2;
        } else {                                        /* less than a bin: between the two nearest */
            const double k = fc / bin;
            s_rk0[r] = (int)floor(k);
            s_rk1[r] = -1;
            s_rfr[r] = (float)(k - floor(k));
        }
        if (fc * half > rate / 2.0) { s_rk0[r] = -1; s_rk1[r] = -1; }   /* (above the microphone's range) */
        for (int w = 0; w < 3; w++) s_rwt[w][r] = powf(10, (rta_weight_db((float)fc, w) - cal_db((float)fc)) / 10);
    }
    for (int i = 0; i < RTA_LINE_PTS; i++) {           /* the line's points: as the spectrogram's rows */
        const double fc = 20.0 * pow(1000.0, (double)i / (RTA_LINE_PTS - 1)), half = pow(1000.0, 0.5 / (RTA_LINE_PTS - 1));
        const double lo = fc / half / bin, hi = fc * half / bin;
        if (hi - lo >= 1.0) {
            s_lk0[i] = (int)floor(lo + 0.5);
            s_lk1[i] = (int)floor(hi + 0.5);
            if (s_lk1[i] > n / 2) s_lk1[i] = n / 2;
        } else {
            const double k = fc / bin;
            s_lk0[i] = (int)floor(k);
            s_lk1[i] = -1;
            s_lfr[i] = (float)(k - floor(k));
        }
        if (fc * half > rate / 2.0) { s_lk0[i] = -1; s_lk1[i] = -1; }
        for (int w = 0; w < 3; w++) s_lwt[w][i] = powf(10, (rta_weight_db((float)fc, w) - cal_db((float)fc)) / 10);
        s_lsm[i] = 0; s_lpk[i] = RTA_FLOOR; s_lpk_age[i] = 0; s_ldb[i] = RTA_FLOOR; s_lpk_db[i] = RTA_FLOOR;
    }
    for (int b = 0; b < RTA_BANDS; b++) {               /* each band's edges, in bins (a bin's span: k -/+ 1/2) */
        const double lo = RTA_FC[b] * pow(2, -1.0 / 6) / bin, hi = RTA_FC[b] * pow(2, 1.0 / 6) / bin;
        int kl = (int)floor(lo + 0.5), kh = (int)floor(hi + 0.5);
        if (kh > n / 2) kh = n / 2;
        s_lo[b] = kl; s_hi[b] = kh;
        s_wlo[b] = (float)(kl + 0.5 - lo);              /* the part of bin kl above the lower edge */
        s_whi[b] = (float)(hi - (kh - 0.5));            /* the part of bin kh below the upper edge */
        if (kl == kh) { s_wlo[b] = (float)(hi - lo); s_whi[b] = 0; }
        for (int w = 0; w < 3; w++) s_wt[w][b] = powf(10, (rta_weight_db(RTA_FC[b], w) - cal_db(RTA_FC[b])) / 10);   /* (the microphone's, at the band's centre) */
        s_smooth[b] = 0;
        s_pk[b] = RTA_FLOOR; s_pk_age[b] = 0;
    }
    fine_build();
    vis_build();
    return true;
}

bool rta_init(int rate)
{
    s_rate = rate;
    if (!s_ring) {
        s_ring = RTA_ALLOC(sizeof(float) * RING);
        s_win = RTA_ALLOC(sizeof(float) * RTA_N_MAX);
        s_x = RTA_ALLOC(sizeof(float) * RTA_N_MAX);
        s_pow = RTA_ALLOC(sizeof(float) * (RTA_N_MAX / 2 + 1));
        if (!s_ring || !s_win || !s_x || !s_pow) return false;
        s_spec = RTA_ALLOC(sizeof(unsigned char) * RTA_COLS * RTA_ROWS);
        s_lsm = RTA_ALLOC(sizeof(float) * RTA_LINE_PTS * 9);
        s_lk0 = RTA_ALLOC(sizeof(int) * RTA_LINE_PTS * 2);
        if (!s_spec || !s_lsm || !s_lk0) return false;
        s_lk1 = s_lk0 + RTA_LINE_PTS;
        s_lfr = s_lsm + RTA_LINE_PTS * 5;
        for (int w = 0; w < 3; w++) s_lwt[w] = s_lfr + RTA_LINE_PTS * (1 + w);
        s_lpk = s_lsm + RTA_LINE_PTS; s_lpk_age = s_lpk + RTA_LINE_PTS; s_ldb = s_lpk_age + RTA_LINE_PTS; s_lpk_db = s_ldb + RTA_LINE_PTS;
        memset(s_spec, 0, sizeof(unsigned char) * RTA_COLS * RTA_ROWS);
        s_ffc = RTA_ALLOC(sizeof(float) * RTA_FINE_MAX * 11);
        s_flo = RTA_ALLOC(sizeof(int) * RTA_FINE_MAX * 2);
        if (!s_ffc || !s_flo) return false;
        s_fhi = s_flo + RTA_FINE_MAX;
        float *f = s_ffc + RTA_FINE_MAX;
        s_fwlo = f; f += RTA_FINE_MAX; s_fwhi = f; f += RTA_FINE_MAX;
        for (int w = 0; w < 3; w++) { s_fwt[w] = f; f += RTA_FINE_MAX; }
        s_fsm = f; f += RTA_FINE_MAX; s_fpk = f; f += RTA_FINE_MAX; s_fpk_age = f; f += RTA_FINE_MAX;
        s_fdb = f; f += RTA_FINE_MAX; s_fpk_db = f;
        s_vk0 = RTA_ALLOC(sizeof(int) * RTA_VIS_MAX * 2);
        s_vlv = RTA_ALLOC(sizeof(float) * RTA_VIS_MAX * 5);
        if (!s_vk0 || !s_vlv) return false;
        s_vk1 = s_vk0 + RTA_VIS_MAX;
        s_vpk = s_vlv + RTA_VIS_MAX; s_vpk_age = s_vpk + RTA_VIS_MAX; s_vout = s_vpk_age + RTA_VIS_MAX; s_vpout = s_vout + RTA_VIS_MAX;
    }
    memset(s_ring, 0, sizeof(float) * RING);
    s_wr = 0;
    s_done = 0;
    return set_size();
}

void rta_feed(const float *x, int n)
{
    if (!s_ring) return;
    unsigned w = s_wr;
    for (int i = 0; i < n; i++) s_ring[(w + (unsigned)i) % RING] = x[i];
    __sync_synchronize();
    s_wr = w + (unsigned)n;
}

const float RTA_TAU[RTA_RESPONSES] = { 0.125f, 0.25f, 0.5f, 1.0f, 2.0f, 5.0f, 10.0f, 0.0f };
static volatile unsigned s_navg;                 /* sets in the average */

void rta_settings(int response, int weighting)
{
    s_resp = response >= 0 && response < RTA_RESPONSES ? response : RTA_FAST;
    s_weight = weighting;
}
void rta_hold_clear(void) { s_clear = true; }
void rta_vis(int nbars) { s_want_vnb = nbars < 0 ? 0 : nbars > RTA_VIS_MAX ? RTA_VIS_MAX : nbars; }

int rta_vis_get(float *level, float *peak, unsigned *count)
{
    for (int tries = 0; tries < 100; tries++) {
        const unsigned a = s_vseq2;
        __sync_synchronize();
        const int nb = s_vnb == s_want_vnb ? s_vnb : 0;
        if (nb) {
            memcpy(level, s_vout, sizeof(float) * (size_t)nb);
            memcpy(peak, s_vpout, sizeof(float) * (size_t)nb);
        }
        const unsigned c = s_vcount;
        __sync_synchronize();
        if (!(a & 1) && a == s_vseq2) { if (count) *count = c; return nb; }
    }
    return 0;
}

void rta_bars_res(int per_oct) { s_want_fres = per_oct == 6 || per_oct == 12 ? per_oct : 3; }

int rta_fine(float *fc, float *level, float *peak)
{
    for (int tries = 0; tries < 100; tries++) {
        const unsigned a = s_fseq;
        __sync_synchronize();
        const int nb = s_fnb;
        if (nb && s_fres == s_want_fres) {
            memcpy(fc, s_ffc, sizeof(float) * (size_t)nb);
            memcpy(level, s_fdb, sizeof(float) * (size_t)nb);
            memcpy(peak, s_fpk_db, sizeof(float) * (size_t)nb);
        }
        __sync_synchronize();
        if (!(a & 1) && a == s_fseq) return s_fres == s_want_fres ? nb : 0;
    }
    return 0;
}
float rta_avg_secs(void) { return s_rate && s_resp == RTA_AVG ? (float)s_navg * (float)rta_hop() / (float)s_rate : 0; }

static float db(float p) { return p > 1e-12f ? 10 * log10f(p) : RTA_FLOOR; }

bool rta_step(void)
{
    if (!s_fft) return false;
    static unsigned cal_seen;
    if (s_want_n != s_n || s_want_hop != s_hop || cal_version() != cal_seen) {   /* a new size or calibration: the levels and peaks start again */
        cal_seen = cal_version();
        s_fseq++; s_vseq2++; __sync_synchronize();
        set_size();
        __sync_synchronize(); s_fseq++; s_vseq2++;
        s_clear = true;
    }
    if (s_want_vnb != s_vnb) {                           /* the visualiser on, off or changed */
        s_vseq2++; __sync_synchronize();
        vis_build();
        __sync_synchronize(); s_vseq2++;
    }
    if (s_want_fres != s_fres) {                         /* a new resolution: its bands, from nothing */
        s_fseq++; __sync_synchronize();
        fine_build();
        __sync_synchronize(); s_fseq++;
    }
    const int n = s_n, hop = s_hop;
    const unsigned w = s_wr;
    if (w - s_done < (unsigned)hop) return false;
    if (w - s_done > RING - (unsigned)n) s_done = w - (unsigned)hop;   /* (fallen behind: catch up to the newest) */
    s_done += (unsigned)hop;
    const unsigned end = s_done;                         /* the window: the n samples before 'end' */
    for (int i = 0; i < n; i++) s_x[i] = s_ring[(end - (unsigned)n + (unsigned)i) % RING] * s_win[i];
    fft_power(s_fft, s_x, s_pow);
    const float dt = (float)hop / (float)s_rate;
    static int last_weight = -1, last_resp = -1;         /* a new weighting: the old levels and peaks don't count */
    if (s_weight != last_weight) {
        last_weight = s_weight; s_clear = true;
        for (int b = 0; b < RTA_BANDS; b++) s_smooth[b] = 0;
        for (int i = 0; i < RTA_LINE_PTS; i++) s_lsm[i] = 0;
        for (int b = 0; b < s_fnb; b++) s_fsm[b] = 0;
    }
    if (s_resp != last_resp) { last_resp = s_resp; s_navg = 0; }   /* (a new response: the average starts again) */
    if (s_clear) {
        s_clear = false;
        s_navg = 0;
        for (int b = 0; b < RTA_BANDS; b++) { s_pk[b] = RTA_FLOOR; s_pk_age[b] = 0; }
        for (int i = 0; i < RTA_LINE_PTS; i++) { s_lpk[i] = RTA_FLOOR; s_lpk_age[i] = 0; }
        for (int b = 0; b < s_fnb; b++) { s_fpk[b] = RTA_FLOOR; s_fpk_age[b] = 0; }
    }
    float a;                                             /* this set's share of the smoothed levels */
    if (s_resp == RTA_AVG) a = 1.0f / (float)(++s_navg);   /* (the first set: all of it) */
    else a = 1 - expf(-dt / RTA_TAU[s_resp]);
    rta_view_t v;
    double total = 0;
    for (int b = 0; b < RTA_BANDS; b++) {
        float p = 0;
        if (s_lo[b] <= n / 2 && s_hi[b] >= 0) {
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
    if (s_vnb) {                                         /* the visualiser: its bars only (not the spectrogram, line or fine bands) */
        s_vseq2++;
        __sync_synchronize();
        for (int b = 0; b < s_vnb; b++) {
            float p = 0;
            for (int k = s_vk0[b]; k <= s_vk1[b]; k++) p += s_pow[k];
            const float l = db(p * s_norm);
            s_vlv[b] = fmaxf(l, s_vlv[b] - RTA_VIS_FALL * dt);    /* up at once, down at RTA_VIS_FALL dB a second */
            if (s_vlv[b] >= s_vpk[b]) { s_vpk[b] = s_vlv[b]; s_vpk_age[b] = 0; }   /* the cap: 0.4 s, then down 15 dB/s */
            else if ((s_vpk_age[b] += dt) > 0.4f) s_vpk[b] = fmaxf(s_vlv[b], s_vpk[b] - 15 * dt);
            s_vout[b] = s_vlv[b]; s_vpout[b] = s_vpk[b];
        }
        s_vcount++;
        __sync_synchronize();
        s_vseq2++;
        s_vseq++;
        __sync_synchronize();
        v.seq = s_view.seq + 1;
        s_view = v;
        __sync_synchronize();
        s_vseq++;
        return true;
    }
    unsigned char *col = s_spec[s_spec_wr % RTA_COLS];  /* the spectrogram's column */
    for (int r = 0; r < RTA_ROWS; r++) {
        float p = 0;
        if (s_rk0[r] < 0) p = 0;
        else if (s_rk1[r] < 0) p = s_pow[s_rk0[r]] + (s_pow[s_rk0[r] + 1] - s_pow[s_rk0[r]]) * s_rfr[r];
        else for (int k = s_rk0[r]; k <= s_rk1[r]; k++) if (s_pow[k] > p) p = s_pow[k];
        const float d = db(p * s_peak_norm * s_rwt[s_weight][r]);
        const float u = (d + 120) * 2;
        col[r] = (unsigned char)(u < 0 ? 0 : u > 255 ? 255 : u + 0.5f);
    }
    __sync_synchronize();
    s_spec_wr = s_spec_wr + 1;
    s_lseq++;                                            /* the line (odd: being written) */
    __sync_synchronize();
    for (int i = 0; i < RTA_LINE_PTS; i++) {
        float p = 0;
        if (s_lk0[i] < 0) p = 0;
        else if (s_lk1[i] < 0) p = s_pow[s_lk0[i]] + (s_pow[s_lk0[i] + 1] - s_pow[s_lk0[i]]) * s_lfr[i];
        else for (int k = s_lk0[i]; k <= s_lk1[i]; k++) if (s_pow[k] > p) p = s_pow[k];
        p *= s_peak_norm * s_lwt[s_weight][i];
        s_lsm[i] += a * (p - s_lsm[i]);
        const float l = db(s_lsm[i]);
        s_ldb[i] = l;
        if (l >= s_lpk[i]) { s_lpk[i] = l; s_lpk_age[i] = 0; }
        else if ((s_lpk_age[i] += dt) > 2.0f) s_lpk[i] = fmaxf(l, s_lpk[i] - 20 * dt);
        s_lpk_db[i] = s_lpk[i];
    }
    __sync_synchronize();
    s_lseq++;
    if (s_fnb) {                                         /* the fine bands (as the 31) */
        s_fseq++;
        __sync_synchronize();
        for (int b = 0; b < s_fnb; b++) {
            float p = 0;
            if (s_flo[b] >= 0) {
                if (s_flo[b] == s_fhi[b]) p = s_pow[s_flo[b]] * s_fwlo[b];
                else {
                    p = s_pow[s_flo[b]] * s_fwlo[b] + s_pow[s_fhi[b]] * s_fwhi[b];
                    for (int k = s_flo[b] + 1; k < s_fhi[b]; k++) p += s_pow[k];
                }
            }
            p *= s_norm * s_fwt[s_weight][b];
            s_fsm[b] += a * (p - s_fsm[b]);
            const float l = db(s_fsm[b]);
            s_fdb[b] = l;
            if (l >= s_fpk[b]) { s_fpk[b] = l; s_fpk_age[b] = 0; }
            else if ((s_fpk_age[b] += dt) > 2.0f) s_fpk[b] = fmaxf(l, s_fpk[b] - 20 * dt);
            s_fpk_db[b] = s_fpk[b];
        }
        __sync_synchronize();
        s_fseq++;
    }
    s_vseq++;                                            /* (odd: being written) */
    __sync_synchronize();
    v.seq = s_view.seq + 1;
    s_view = v;
    __sync_synchronize();
    s_vseq++;
    return true;
}

unsigned rta_spec_count(void) { return s_spec_wr; }

void rta_line(float *level, float *peak)
{
    if (!s_ldb) { for (int i = 0; i < RTA_LINE_PTS; i++) level[i] = peak[i] = RTA_FLOOR; return; }
    for (int tries = 0; tries < 100; tries++) {
        const unsigned a = s_lseq;
        __sync_synchronize();
        memcpy(level, s_ldb, sizeof(float) * RTA_LINE_PTS);
        memcpy(peak, s_lpk_db, sizeof(float) * RTA_LINE_PTS);
        __sync_synchronize();
        if (!(a & 1) && a == s_lseq) return;
    }
}

bool rta_spec_next(unsigned *seen, unsigned char *col)
{
    const unsigned w = s_spec_wr;
    if (!s_spec || *seen == w) return false;
    if (w - *seen > RTA_COLS - 2) *seen = w - (RTA_COLS - 2);   /* (far behind: from the oldest kept, with a margin) */
    memcpy(col, s_spec[*seen % RTA_COLS], RTA_ROWS);
    (*seen)++;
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
