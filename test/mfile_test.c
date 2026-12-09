/* The measurement files: saved and loaded back the same; the text and the WAV; names; listing. */
#include "mfile.h"
#include <stdio.h>
#include <string.h>
#include <math.h>
#include <sys/stat.h>

static int fails;
#define CHECK(c) do { if (!(c)) { printf("FAIL %d: %s\n", __LINE__, #c); fails++; } } while (0)

int main(void)
{
    const char *dir = "/tmp/liza_mfile";
    mkdir(dir, 0777);
    static meas_result_t r, back;
    for (int i = 0; i < MEAS_PTS; i++) { r.resp[i] = -10 + 0.01f * i; r.h2[i] = -50; r.h3[i] = -60; r.thd[i] = -49; r.noise[i] = -80; }
    for (int i = 0; i < MEAS_IR_N; i++) r.ir[i] = sinf((float)i * 0.01f) * expf(-(float)i / 3000.0f);
    for (int b = 0; b < MEAS_RT_BANDS; b++) r.rt[b] = 0.3f + 0.01f * b;
    r.delay_ms = 6.5f; r.snr_db = 87; r.rec_peak = 0.08f;
    meas_meta_t m = { "Living room L", "KEF LS50", "Marantz MPM-1000U", "1 m on axis, tweeter height", -30, 1 }, mb;
    char safe[MFILE_TEXT], path[300];
    mfile_safe_name("  Living room: L / test?  ", safe, sizeof(safe));
    printf("safe name: \"%s\"\n", safe);
    CHECK(!strcmp(safe, "Living room L test"));
    snprintf(path, sizeof(path), "%s/%s.lzm", dir, m.name);
    CHECK(mfile_save(path, &m, &r));
    CHECK(mfile_load(path, &mb, &back));
    CHECK(!strcmp(mb.name, m.name) && !strcmp(mb.speaker, m.speaker) && !strcmp(mb.mic, m.mic) && !strcmp(mb.notes, m.notes));
    CHECK(mb.level_db == -30 && mb.out == 1);
    CHECK(!memcmp(&back, &r, sizeof(r)));
    struct stat st;
    stat(path, &st);
    printf("saved and loaded: the same (%ld bytes)\n", (long)st.st_size);
    meas_meta_t only;
    CHECK(mfile_load(path, &only, NULL) && !strcmp(only.speaker, "KEF LS50"));
    snprintf(path, sizeof(path), "%s/%s.txt", dir, m.name);
    CHECK(mfile_export_txt(path, &m, &r));
    FILE *f = fopen(path, "r");
    char line[200]; int data = 0, com = 0; float f0 = 0, l0 = 0;
    while (f && fgets(line, sizeof(line), f)) { if (line[0] == '*') com++; else { if (!data) sscanf(line, "%f %f", &f0, &l0); data++; } }
    if (f) fclose(f);
    printf("text: %d comment lines, %d points, first %.1f Hz %.2f dB\n", com, data, f0, l0);
    CHECK(data == MEAS_PTS && com >= 5 && fabsf(f0 - 20) < 0.01f && fabsf(l0 + 10) < 0.01f);
    snprintf(path, sizeof(path), "%s/%s_ir.wav", dir, m.name);
    CHECK(mfile_export_wav(path, &r));
    stat(path, &st);
    CHECK(st.st_size == 44 + MEAS_IR_N * 4);
    /* a second one; the list, sorted; removing one takes its three files */
    meas_meta_t m2 = m;
    strcpy(m2.name, "Bedroom");
    snprintf(path, sizeof(path), "%s/%s.lzm", dir, m2.name);
    CHECK(mfile_save(path, &m2, &r));
    char names[8][MFILE_TEXT];
    int n = mfile_list(dir, names, 8);
    printf("listed: %d (%s, %s)\n", n, n > 0 ? names[0] : "", n > 1 ? names[1] : "");
    CHECK(n == 2 && !strcmp(names[0], "Bedroom") && !strcmp(names[1], "Living room L"));
    CHECK(mfile_remove(dir, "Living room L"));
    snprintf(path, sizeof(path), "%s/Living room L_ir.wav", dir);
    CHECK(stat(path, &st) != 0 && mfile_list(dir, names, 8) == 1);
    mfile_remove(dir, "Bedroom");
    /* not a measurement: refused */
    snprintf(path, sizeof(path), "%s/junk.lzm", dir);
    f = fopen(path, "w"); fputs("hello", f); fclose(f);
    CHECK(!mfile_load(path, &mb, &back));
    remove(path);
    printf(fails ? "%d FAILED\n" : "all passed\n", fails);
    return fails != 0;
}
