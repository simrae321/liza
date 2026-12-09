/*
 * SPDX-FileCopyrightText: 2026 S. Rae
 * SPDX-License-Identifier: Apache-2.0
 */
/* The signal generator: pink noise, white noise or a sine, to the left, right or both outputs.
 *
 * The level is in dBFS as the analyser reads it: a sine at -20 dBFS has its peaks at 0.1 of full
 * scale, and noise at -20 dBFS has the same RMS as that sine (so it reads -20 dBFS on the total).
 * Noise is held at -12 dBFS at most, so its peaks don't clip.
 *
 * Changes are smooth: the level moves over 20 ms, a new frequency keeps the sine's phase, and a new
 * kind of signal fades the old one out first. So nothing clicks (a click is a test signal of its own,
 * and hard on a tweeter). */
#pragma once
#include <stdbool.h>

enum { GEN_PINK, GEN_WHITE, GEN_SINE, GEN_KINDS };
enum { GEN_LEFT = 1, GEN_RIGHT = 2, GEN_BOTH = 3 };
#define GEN_NOISE_MAX_DB (-12.0f)

typedef struct {
    bool on;
    int kind;               /* GEN_PINK, GEN_WHITE, GEN_SINE */
    float hz;               /* the sine's frequency */
    float db;               /* the level, dBFS */
    int out;                /* GEN_LEFT, GEN_RIGHT, GEN_BOTH */
} gen_cfg_t;

void gen_init(int rate);
void gen_set(const gen_cfg_t *c);       /* from any task: taken up at the next block */
void gen_get(gen_cfg_t *c);
/* n samples: the left and right outputs, and the signal itself (for a mono speaker output) */
void gen_render(float *l, float *r, float *mono, int n);
/* Play n samples of buf once (a measurement's sweep) instead of the generator, to 'out'; then silence
 * until gen_play_stop. The generator's own signal waits meanwhile (stop it first: it would cut off). */
void gen_play(const float *buf, int n, int out);
int gen_play_pos(void);                 /* samples played so far */
void gen_play_stop(void);
