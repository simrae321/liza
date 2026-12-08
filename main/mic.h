/* The USB microphone: Espressif's USB Audio Class 1 driver (usb_host_uac) on the 7B's USB-A port.
 * Plugged in or out at any time. Its sound goes to the analyser (rta.c) as mono float. */
#pragma once
#include <stdbool.h>

void mic_start(void);                    /* the USB host and the driver; once, at start-up */

typedef struct {
    bool connected;
    char name[40];                       /* "MPM-1000U" ... */
    int rate, bits, channels;
} mic_info_t;
void mic_info(mic_info_t *out);
extern volatile int g_rta_rate;          /* the analyser's rate: the microphone feeds it only when it matches */
