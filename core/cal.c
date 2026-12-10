/*
 * SPDX-FileCopyrightText: 2026 S. Rae
 * SPDX-License-Identifier: Apache-2.0
 */
/* The microphone's calibration: see cal.h. */
#include "cal.h"
#include "meas.h"
#include <stdio.h>
#include <string.h>
#include <math.h>
#include <ctype.h>

static float s_pts[MEAS_PTS];
static bool s_on;
static volatile unsigned s_ver;

bool cal_parse(const char *path, float *pts, char *info, int n)
{
    FILE *f = fopen(path, "r");
    if (!f) return false;
    static float fr[2048], lv[2048];             /* (the file's points, in order of frequency) */
    int k = 0;
    char line[200];
    while (k < 2048 && fgets(line, sizeof(line), f)) {
        const char *p = line;
        while (*p == ' ' || *p == '\t') p++;
        if (!isdigit((unsigned char)*p) && *p != '.') continue;   /* comments, headers, the "Sens Factor" line */
        float a, b;
        if (sscanf(p, "%f%*[ \t,;]%f", &a, &b) != 2 || a <= 0) continue;
        if (k && a <= fr[k - 1]) continue;       /* (in order only) */
        fr[k] = a; lv[k] = b; k++;
    }
    fclose(f);
    if (k < 2) return false;
    float lo = 1e9f, hi = -1e9f;
    int j = 0;
    for (int i = 0; i < MEAS_PTS; i++) {         /* between the file's points, on a log scale; flat past its ends */
        const float hz = MEAS_HZ(i);
        float v;
        if (hz <= fr[0]) v = lv[0];
        else if (hz >= fr[k - 1]) v = lv[k - 1];
        else {
            while (j < k - 2 && fr[j + 1] < hz) j++;
            const float t = logf(hz / fr[j]) / logf(fr[j + 1] / fr[j]);
            v = lv[j] + t * (lv[j + 1] - lv[j]);
        }
        pts[i] = v;
        if (v < lo) lo = v;
        if (v > hi) hi = v;
    }
    if (info) snprintf(info, (size_t)n, "%d points, %g Hz to %g kHz, %+.1f to %+.1f dB", k, (double)fr[0], (double)fr[k - 1] / 1000,
                       (double)lo, (double)hi);
    return true;
}

void cal_set(const float *pts)
{
    if (pts) { memcpy(s_pts, pts, sizeof(s_pts)); s_on = true; }
    else s_on = false;
    s_ver++;
}

const float *cal_get(void) { return s_on ? s_pts : NULL; }
unsigned cal_version(void) { return s_ver; }

float cal_db(float hz)
{
    if (!s_on) return 0;
    if (hz <= 20) return s_pts[0];
    if (hz >= 20000) return s_pts[MEAS_PTS - 1];
    const float x = (MEAS_PTS - 1) * log10f(hz / 20.0f) / 3.0f;
    const int i = (int)x;
    const float t = x - (float)i;
    return i + 1 < MEAS_PTS ? s_pts[i] * (1 - t) + s_pts[i + 1] * t : s_pts[MEAS_PTS - 1];
}
