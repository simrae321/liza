/*
 * SPDX-FileCopyrightText: 2026 S. Rae
 * SPDX-License-Identifier: Apache-2.0
 */
/* The microphone's calibration: how far its response is from flat, by frequency, as a measurement
 * microphone's calibration file gives it (UMIK-1 style text: a frequency and a level a line, maybe a
 * phase after them; lines starting with * or " are comments, as is a "Sens Factor" line).
 *
 * Kept on the measurements' grid (MEAS_PTS points, 20 Hz to 20 kHz, log), held flat beyond the file's
 * ends. Wherever Liza reads a level at a frequency, it takes the microphone's off (subtracts it): the
 * bars, the line, the spectrogram, the measurements (the harmonics at their own frequencies). */
#pragma once
#include <stdbool.h>

/* a calibration file onto the grid (dB); info: a line about it ("212 points, 10 Hz - 24 kHz,
 * -3.1 to +2.4 dB"); false if it isn't one */
bool cal_parse(const char *path, float *pts, char *info, int n);
void cal_set(const float *pts);         /* the one in use (copied); NULL: none */
const float *cal_get(void);             /* (NULL: none) */
float cal_db(float hz);                 /* the microphone's level at hz, to take off (0 with none) */
unsigned cal_version(void);             /* changes with each cal_set (for the analysis to see) */
