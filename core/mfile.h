/*
 * SPDX-FileCopyrightText: 2026 S. Rae
 * SPDX-License-Identifier: Apache-2.0
 */
/* Measurements as files (on the SD card, in /sdcard/liza):
 *
 *   NAME.lzm     Liza's own: the details below and everything measured (the response, the harmonics,
 *                the noise floor, the impulse response, the reverberation time), to load again.
 *   NAME.txt     the frequency response as text, a frequency and a level a line with "*" comment
 *                lines first (as REW and most other programs import).
 *   NAME_ir.wav  the impulse response: 48 kHz, 32-bit float, mono (REW imports these too).
 *
 * The .lzm: "LIZM", a version, then each field with its size, little-endian floats: if a later
 * version adds fields, it can still read these. */
#pragma once
#include <stdbool.h>
#include "meas.h"

#define MFILE_TEXT 48                   /* each detail, with its 0 */

typedef struct {
    char name[MFILE_TEXT], speaker[MFILE_TEXT], mic[MFILE_TEXT], notes[96];
    int level_db;                       /* the sweep's level, dBFS */
    int out;                            /* 1 left, 2 right, 3 both */
} meas_meta_t;

bool mfile_save(const char *path, const meas_meta_t *m, const meas_result_t *r);
bool mfile_load(const char *path, meas_meta_t *m, meas_result_t *r);   /* r may be NULL: the details only */
bool mfile_export_txt(const char *path, const meas_meta_t *m, const meas_result_t *r);
bool mfile_export_wav(const char *path, const meas_result_t *r);
/* a name made safe for a file name: letters, digits, space, - _ ( ) . kept; others dropped; trimmed */
void mfile_safe_name(const char *name, char *out, int n);

/* the .lzm files in a folder, sorted by name: n found (at most max), their names without .lzm */
int mfile_list(const char *dir, char names[][MFILE_TEXT], int max);
int mfile_list_ext(const char *dir, const char *ext, char names[][MFILE_TEXT], int max);   /* (ext: ".lzt", 4 letters) */
/* the three files of one name in a folder, removed */
bool mfile_remove(const char *dir, const char *name);
