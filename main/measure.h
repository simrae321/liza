/*
 * SPDX-FileCopyrightText: 2026 S. Rae
 * SPDX-License-Identifier: Apache-2.0
 */
/* A measurement on the board: the sweep (core/meas.c) played through the generator's output while the
 * USB microphone records, then analysed. Its own task (core 0, low priority), so the screen keeps
 * going; about 4.2 s of sound, then the analysis (a second or two). */
#pragma once
#include <stdbool.h>
#include "meas.h"

enum { MEASURE_IDLE, MEASURE_RECORDING, MEASURE_ANALYSING, MEASURE_DONE, MEASURE_FAILED };

bool measure_start(float level_db, int out);    /* false if one is running already */
/* the state, how far through (0-100), and a message (why it failed, or a warning with a result) */
int measure_status(int *pct, char *msg, int n);
bool measure_result(meas_result_t *r);           /* the latest result, once (true when it's new) */
void measure_feed(const float *x, int n, int rate);   /* from the microphone */
