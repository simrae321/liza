/*
 * SPDX-FileCopyrightText: 2026 S. Rae
 * SPDX-License-Identifier: Apache-2.0
 */
/* Measurements as files: see mfile.h. */
#include "mfile.h"
#include <stdio.h>
#include <string.h>
#include <stdint.h>
#include <stdlib.h>
#include <ctype.h>
#include <dirent.h>
#include <math.h>
#include <strings.h>

#ifdef ESP_PLATFORM
#include "esp_heap_caps.h"
#define BIG_ALLOC(n) heap_caps_malloc((n), MALLOC_CAP_SPIRAM)
#define BIG_FREE(p) heap_caps_free(p)
#else
#define BIG_ALLOC(n) malloc(n)
#define BIG_FREE(p) free(p)
#endif

#define MAGIC "LIZM"
#define VERSION 1

/* each field: a 4-letter tag, its length in bytes, the bytes */
static bool put(FILE *f, const char *tag, const void *p, uint32_t n)
{
    return fwrite(tag, 1, 4, f) == 4 && fwrite(&n, 4, 1, f) == 1 && fwrite(p, 1, n, f) == n;
}

bool mfile_save(const char *path, const meas_meta_t *m, const meas_result_t *r)
{
    char tmp[300];
    snprintf(tmp, sizeof(tmp), "%s.new", path);         /* written whole, then put in place */
    FILE *f = fopen(tmp, "wb");
    if (!f) return false;
    const uint32_t v = VERSION, pts = MEAS_PTS, irn = MEAS_IR_N;
    const int32_t ints[2] = { m->level_db, m->out };
    const float vals[3] = { r->delay_ms, r->snr_db, r->rec_peak };
    bool ok = fwrite(MAGIC, 1, 4, f) == 4 && fwrite(&v, 4, 1, f) == 1
           && put(f, "NAME", m->name, sizeof(m->name)) && put(f, "SPKR", m->speaker, sizeof(m->speaker))
           && put(f, "MIC ", m->mic, sizeof(m->mic)) && put(f, "NOTE", m->notes, sizeof(m->notes))
           && put(f, "SETS", ints, sizeof(ints)) && put(f, "NPTS", &pts, 4) && put(f, "NIR ", &irn, 4)
           && put(f, "RESP", r->resp, sizeof(r->resp)) && put(f, "H2  ", r->h2, sizeof(r->h2))
           && put(f, "H3  ", r->h3, sizeof(r->h3)) && put(f, "THD ", r->thd, sizeof(r->thd))
           && put(f, "NOIS", r->noise, sizeof(r->noise)) && put(f, "IR  ", r->ir, sizeof(r->ir))
           && put(f, "RT  ", r->rt, sizeof(r->rt)) && put(f, "VALS", vals, sizeof(vals));
    ok = (fclose(f) == 0) && ok;
    if (!ok) { remove(tmp); return false; }
    remove(path);
    if (rename(tmp, path) != 0) { remove(tmp); return false; }
    return true;
}

static void text_field(char *dst, size_t cap, const char *src, uint32_t n)
{
    const size_t k = n < cap ? n : cap;
    memcpy(dst, src, k);
    dst[cap - 1] = 0;
}

bool mfile_load(const char *path, meas_meta_t *m, meas_result_t *r)
{
    FILE *f = fopen(path, "rb");
    if (!f) return false;
    char magic[4];
    uint32_t v = 0;
    bool ok = fread(magic, 1, 4, f) == 4 && !memcmp(magic, MAGIC, 4) && fread(&v, 4, 1, f) == 1 && v >= 1;
    memset(m, 0, sizeof(*m));
    if (r) for (int i = 0; i < MEAS_PTS; i++) r->resp[i] = r->h2[i] = r->h3[i] = r->thd[i] = r->noise[i] = MEAS_NONE;
    uint32_t pts = 0, irn = 0;
    const uint32_t cap = MEAS_IR_N * 4;                  /* (the largest field: 96 KB, in PSRAM) */
    char *buf = BIG_ALLOC(cap);
    if (!buf) ok = false;
    while (ok) {
        char tag[4];
        uint32_t n;
        if (fread(tag, 1, 4, f) != 4 || fread(&n, 4, 1, f) != 1) break;      /* the end */
        if (n > cap) { ok = false; break; }
        if (fread(buf, 1, n, f) != n) { ok = false; break; }
        if (!memcmp(tag, "NAME", 4)) text_field(m->name, sizeof(m->name), buf, n);
        else if (!memcmp(tag, "SPKR", 4)) text_field(m->speaker, sizeof(m->speaker), buf, n);
        else if (!memcmp(tag, "MIC ", 4)) text_field(m->mic, sizeof(m->mic), buf, n);
        else if (!memcmp(tag, "NOTE", 4)) text_field(m->notes, sizeof(m->notes), buf, n);
        else if (!memcmp(tag, "SETS", 4) && n >= 8) { int32_t s[2]; memcpy(s, buf, 8); m->level_db = s[0]; m->out = s[1]; }
        else if (!memcmp(tag, "NPTS", 4) && n == 4) memcpy(&pts, buf, 4);
        else if (!memcmp(tag, "NIR ", 4) && n == 4) memcpy(&irn, buf, 4);
        else if (!r) continue;
        else if (!memcmp(tag, "RESP", 4) && n == sizeof(r->resp) && pts == MEAS_PTS) memcpy(r->resp, buf, n);
        else if (!memcmp(tag, "H2  ", 4) && n == sizeof(r->h2) && pts == MEAS_PTS) memcpy(r->h2, buf, n);
        else if (!memcmp(tag, "H3  ", 4) && n == sizeof(r->h3) && pts == MEAS_PTS) memcpy(r->h3, buf, n);
        else if (!memcmp(tag, "THD ", 4) && n == sizeof(r->thd) && pts == MEAS_PTS) memcpy(r->thd, buf, n);
        else if (!memcmp(tag, "NOIS", 4) && n == sizeof(r->noise) && pts == MEAS_PTS) memcpy(r->noise, buf, n);
        else if (!memcmp(tag, "IR  ", 4) && n == sizeof(r->ir) && irn == MEAS_IR_N) memcpy(r->ir, buf, n);
        else if (!memcmp(tag, "RT  ", 4) && n == sizeof(r->rt)) memcpy(r->rt, buf, n);
        else if (!memcmp(tag, "VALS", 4) && n >= 12) { float x[3]; memcpy(x, buf, 12); r->delay_ms = x[0]; r->snr_db = x[1]; r->rec_peak = x[2]; }
        /* (anything else: a later version's, skipped) */
    }
    fclose(f);
    BIG_FREE(buf);
    return ok && m->name[0];
}

bool mfile_export_txt(const char *path, const meas_meta_t *m, const meas_result_t *r)
{
    FILE *f = fopen(path, "w");
    if (!f) return false;
    static const char *const outs[4] = { "", "left", "right", "both" };
    fprintf(f, "* Liza measurement: %s\n* Speaker: %s\n* Microphone: %s\n* Notes: %s\n", m->name, m->speaker, m->mic, m->notes);
    fprintf(f, "* Sweep: %d dBFS, %s; arrival %.2f ms; %.0f dB over the noise\n", m->level_db, outs[m->out & 3],
            (double)r->delay_ms, (double)r->snr_db);
    fprintf(f, "* Level in dB against the sweep (0 dB: as loud in as out); 1/94 octave points, unsmoothed, the room's 500 ms\n");
    fprintf(f, "* Freq(Hz) Level(dB)\n");
    for (int i = 0; i < MEAS_PTS; i++)
        if (r->resp[i] > MEAS_NONE) fprintf(f, "%.3f %.3f\n", (double)MEAS_HZ(i), (double)r->resp[i]);
    return fclose(f) == 0;
}

static bool w32(FILE *f, uint32_t v) { return fwrite(&v, 4, 1, f) == 1; }
static bool w16(FILE *f, uint16_t v) { return fwrite(&v, 2, 1, f) == 1; }

bool mfile_export_wav(const char *path, const meas_result_t *r)
{
    FILE *f = fopen(path, "wb");
    if (!f) return false;
    const uint32_t data = MEAS_IR_N * 4;
    bool ok = fwrite("RIFF", 1, 4, f) == 4 && w32(f, 36 + data) && fwrite("WAVEfmt ", 1, 8, f) == 8
           && w32(f, 16) && w16(f, 3) && w16(f, 1) && w32(f, MEAS_RATE) && w32(f, MEAS_RATE * 4) && w16(f, 4) && w16(f, 32)
           && fwrite("data", 1, 4, f) == 4 && w32(f, data) && fwrite(r->ir, 4, MEAS_IR_N, f) == MEAS_IR_N;
    ok = (fclose(f) == 0) && ok;
    return ok;
}

void mfile_safe_name(const char *name, char *out, int n)
{
    int k = 0;
    for (const char *p = name; *p && k < n - 1; p++) {
        const unsigned char c = (unsigned char)*p;
        if (isalnum(c) || c == ' ' || c == '-' || c == '_' || c == '(' || c == ')' || c == '.') {
            if (c == ' ' && (k == 0 || out[k - 1] == ' ')) continue;   /* no leading or double spaces */
            out[k++] = (char)c;
        }
    }
    while (k > 0 && (out[k - 1] == ' ' || out[k - 1] == '.')) k--;   /* nor trailing ones */
    out[k] = 0;
}

static int cmp(const void *a, const void *b) { return strcasecmp((const char *)a, (const char *)b); }

int mfile_list(const char *dir, char names[][MFILE_TEXT], int max) { return mfile_list_ext(dir, ".lzm", names, max); }

int mfile_list_ext(const char *dir, const char *ext, char names[][MFILE_TEXT], int max)
{
    DIR *d = opendir(dir);
    if (!d) return 0;
    int n = 0;
    struct dirent *e;
    while ((e = readdir(d)) && n < max) {
        const size_t l = strlen(e->d_name);
        if (l > 4 && l - 4 < MFILE_TEXT && !strcasecmp(e->d_name + l - 4, ext)) {
            memcpy(names[n], e->d_name, l - 4);
            names[n][l - 4] = 0;
            n++;
        }
    }
    closedir(d);
    qsort(names, (size_t)n, MFILE_TEXT, cmp);
    return n;
}

bool mfile_remove(const char *dir, const char *name)
{
    char p[300];
    snprintf(p, sizeof(p), "%s/%s.lzm", dir, name);
    const bool ok = remove(p) == 0;
    snprintf(p, sizeof(p), "%s/%s.txt", dir, name);
    remove(p);
    snprintf(p, sizeof(p), "%s/%s_ir.wav", dir, name);
    remove(p);
    return ok;
}
