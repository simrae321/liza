/* The analysis task: sets the analyser up for the microphone's rate, and works out a new set of
 * levels whenever the microphone has given another hop of samples. On the second core (Liza makes no
 * sound, so it has that core to itself). */
#pragma once

void analyser_start(void);
extern volatile float g_rta_load;       /* the analysis's share of its core over the last 2 s (0..1) */
