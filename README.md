# Liza: an audio spectrum analyser

A real-time spectrum analyser, signal generator and speaker/room measurer on the ESP32-P4 7" board (Waveshare ESP32-P4-WIFI6-Touch-LCD-7B), with a
USB microphone (USB Audio Class 1, such as the Marantz MPM-1000U) in its USB-A port.

## The start page
At power-on a splash screen shows LIZA and "Audio analysis at your fingertips" over a row of
spectrum bars for 3 seconds, then fades to the start page (tap it to go straight there).

Liza starts with a choice: **Development testing** (everything below: the analyser, the generator and
the measurements), **Production testing** (pass or fail against your standards) or the **Visualiser**,
and **Settings**.
Tap **LIZA** at the top left of any page to come back.

## Visualiser
The microphone's sound as 128 bars across the whole screen, with no figures; only **LIZA** at the top
left, to come back. It's built to keep up with the music:
- The analyser runs a 4096-point FFT every 512 samples while it's showing (an 85 ms window, a new set
  every 10.7 ms, about a quarter of a core) instead of the development screen's 16384 points (341 ms),
  and works out only these bars. The development screen's size comes back on leaving.
- The bars are coloured by height as a rainbow: dark blue at the foot through cyan, green, yellow and
  orange to bright red at the top, with white caps.
- The bars run from 30 Hz to 16 kHz: a bin each (11.7 Hz) up to about 310 Hz, then 1/18 octave each.
  Each jumps up at once and falls 50 dB a second; the white caps hold 0.4 s, then fall.
- The scale follows the music: its top sits just above the loudest cap, easing down 4 dB a second, over
  54 dB.
- The screen is one canvas; each frame repaints only the parts of the bars that moved. The log says
  how many frames a second it manages, every 10 s ("vis: ... frames a second drawn").

## Settings
- **Microphone calibration:** a measurement microphone's calibration file (UMIK-1 style text: a
  frequency and a level a line, maybe a phase after; comment lines and "Sens Factor" are skipped) goes
  in `liza/cal` on the card. Choose it and **Use**: it's kept (in the board's own memory, so it's there
  without the card), and its level at each frequency is taken off every level Liza reads: the bars,
  the line, the spectrogram, and measurements (the harmonics at their own frequencies). **None** stops
  it. Curves measured before keep what they had. In production the microphone is in the standards and
  the units alike, so a calibration changes nothing there (but use the same one for both).
- **Production testing:** the sweep's **level** (−50 to −12 dBFS) and the **channel** (Left or Right:
  speakers are tested one at a time), the same for every production test.

## Production testing
For speakers and drivers: a reference made from your **standards** (known-good units), then each unit
tested against it for **sensitivity** and **response**, with a big **PASS** or **FAIL**.

**Setup** (the tab at the top right):
- **Product:** its name (the on-screen keyboard), which names the files.
- **Standards:** how many make the reference (1 to 10). **Measure standard 1 of N** for each in turn,
  each in the same place as the units will be. The graph shows each standard, the reference (their
  average, in white) and the tolerance (shaded). The line under the buttons says how far the
  standards differ from their average, and warns if that's close to the tolerance. **Start again**
  for a new reference.
- The level and the channel are in **Settings** (the same for every test). **Window** (Auto: up to the first reflection, Room, or 2 to 20 ms)
  and **Smoothing** (none to 1/3 octave), as in Development's Measure view. A new window or smoothing
  makes the reference again from the standards measured (a test loaded from the card has only its
  reference: measure the standards again to change those two).
- **Response:** the range checked (a third of an octave a step; 100 Hz to 10 kHz to start with) and
  the tolerance (+-3 dB to start with, 0.5 dB a step).
- **Sensitivity:** its band (315 Hz to 3.2 kHz) and tolerance (+-2 dB): the unit's mean level over the
  band against the reference's.
- **Woofer polarity:** on or off, and its band (80 to 400 Hz to start with; at least an octave). A
  driver wired the wrong way round has the same frequency response, so only this catches it: the
  impulse response filtered to the band, from 1 ms before the arrival to 30 ms after, compared with
  the standards' (averaged), as a match from +1 (the same) to -1 (upside down), at the best of small
  shifts in time (up to 0.5 ms). +0.5 or more passes, -0.5 or less is reversed, between is unclear
  (measure it again). The setup line says whether the standards agree among themselves. The tweeter
  isn't checked on its own: reversed, it leaves a dip or a peak at the crossover, which the response
  check finds. The amplifier, the microphone and the jig are the same for the standards and the
  units, so if any of them inverts, it cancels. A test saved before this has no polarity reference:
  measure its standards again to check polarity with it.
- **Save test** keeps it on the card, in `liza/tests`, as `PRODUCT.lzt`; **Load test** brings one back.

**Test:**
- **Serial number:** typed for each unit (the keyboard comes up in capitals; its tick starts the
  test). TEST won't start without one, and it's cleared after each unit for the next.
- **TEST** measures the unit in place (about 6 s), then **PASS** (green) or **FAIL** (red) with the
  reason: "Woofer polarity reversed (match -1.00)", "Sensitivity 4.0 dB low (limit +-2.0)", or
  "Response 5.3 dB low at 2.5 kHz (out of limits 2.2 kHz to 2.8 kHz); sensitivity -0.8 dB". A pass
  gives both: "Sensitivity -1.0 dB (limit +-2.0), response within 1.2 dB (limit +-3.0)".
- The graph shows the unit **as measured** (green or red) over the reference (white) and its band, so a
  difference in level shows at a glance. Over the unit, **dashed**, is the reference moved to the unit's
  level: the response check is the unit's shape against that, within the tolerance. So a narrow
  deviation (say round the crossover) can be allowed by the response tolerance, while the sensitivity
  check (the average over its band) catches a broad one, such as a driver of the wrong impedance; a
  unit that's simply quieter fails on sensitivity, not twice.
- How many were tested, passed and failed. Each unit goes into the log on the card,
  `liza/tests/PRODUCT_log.csv` (a spreadsheet opens it): its serial number, PASS or FAIL, its
  sensitivity, its largest difference in shape and where, the range outside the limits, the reason,
  the woofer polarity's match, and "yes" if it's a retest (a serial number already in the log).
- Each unit's measurement is saved too, in `liza/tests/PRODUCT/SERIAL.lzm` (everything measured, with
  the product, microphone and result in its details) and `SERIAL.txt` (its frequency response as text,
  for REW or a spreadsheet). A retest replaces the files with the latest; the log keeps every test.
- The microphone's own colouring is in the standards and the units alike, so it cancels: an
  uncalibrated microphone is fine here. What matters is putting each unit in exactly the same place
  (a jig), and a quiet room, or the Auto window to leave the room out.

## Development testing
Four views, chosen at the top: **Bars**, **Line**, **Spectrogram** and **Measure**.
- **31 bars**, one each third of an octave from 20 Hz to 20 kHz (the ISO centres), on a dB scale, with
  a **peak mark** on each (held for 2 s, then falling 20 dB a second). A bar turns red above −3 dBFS.
  **Bands** gives finer bars instead: 61 at 1/6 octave or 121 at 1/12, worked out the same way (the same
  weighting, response and peak hold). With the 16384 FFT a tone reads true in them from about 50 Hz up
  at 1/6 and 100 Hz at 1/12; lower down the bands are narrower than the FFT's detail, so a tone reads
  low and spreads into its neighbours (noise still reads right). A smaller FFT moves that limit up.
- **The line:** the FFT's full detail as a curve, one point per pixel from 20 Hz to 20 kHz on a log
  scale, shaded underneath, with its peak hold as a thin white line. Each point is the loudest FFT bin
  near it, so a pure tone reads its true level (−6 dB for a half-scale sine, within about 1.4 dB
  between bins); noise reads lower than on the bars, as each point holds less of it.
  **Tap the graph** for a marker and a readout: the frequency, the level, and the nearest note (for
  example "1.00 kHz −12.7 dB B5 +21 cents"). Drag it along; a tap snaps to the top of a tone within
  8 pixels; tap the marker again to remove it. The points are 0.7% apart (12 cents), so a note is
  read to within about 6 cents. Response, Weighting, Peaks, Clear, Freeze and Range all apply.
  **Smoothing** (None, 1/12, 1/6 or 1/3 octave; tap to step through) averages the curve over that
  width, on power, for an easier read of a speaker's or room's overall shape; the marker reads the
  smoothed curve. (A pure tone reads lower smoothed: its power is shared over the width.)
- **The spectrogram:** a scrolling waterfall, newest at the right, about 20 seconds across. Frequency
  goes up the side on a log scale from 20 Hz to 20 kHz; colour is the level, black through purple and
  orange to pale yellow over the Range chosen (the key is under the graph). Where several FFT bins
  fall on one row it shows the loudest, so a tone stays a sharp line. Weighting, Freeze and Range
  apply to it; Response and Peaks don't (it isn't smoothed).
- **Measure:** plays a sweep (20 Hz to 20 kHz, 2.7 s) through the output and records it with the
  microphone, then shows the **frequency response** (in dB against the sweep: 0 dB means what came
  back was as loud as what went out) and, from the same sweep, the **2nd and 3rd harmonics** (H2 in
  blue, H3 in green), drawn at the frequency of the tone that made them: a harmonic curve 40 dB below
  the response is 1% distortion. It's Farina's method, as in Music Only's room measurement.
  - **Measure** starts one (it stops the Signal generator first); keep quiet for about 4 seconds.
    The button shows its progress, then a second or two of working out.
  - **Output** left, right or both.
  - **Show: Resp. or IR.** The frequency response, or the chosen curve's **impulse response**: the
    direct sound, then each reflection as a spike (every millisecond later is about 34 cm further).
    - **Zoom:** 5, 20, 100 or 500 ms from 1 ms before the arrival (tap to step through). At 5-20 ms:
      the speaker's own ringing and the first reflections; at 100-500 ms: the room dying away.
    - **Scale:** dB (the energy-time curve, against the peak: reflections and the decay are easy to
      see) or Linear.
    - The line at the top gives the **reverberation time** (RT60) in octaves from 125 Hz to 4 kHz:
      the energy left after each moment (Schroeder), less the noise, fitted from -5 to -35 dB (T30),
      or -25 dB (T20) where it doesn't fall that far. "--" where it can't be read (headphones, or a
      room too quiet against its noise). The bass bands vary more from one measurement to the next.
    - **Tap a reflection** (a tap snaps to the nearest spike) for its time after the direct sound,
      its level, and how much further it came.
    - The response is worked out from the part shaded (with a Window: all 500 ms otherwise).
  - **Window** (gating): which part of the impulse response the frequency response comes from.
    - **Room:** all 500 ms, so the room's reflections and its first half second are in it.
    - **Auto:** up to a quarter of a millisecond before the first reflection (the first sharp copy of
      the direct sound within 20 dB of it, from 1 to 50 ms): the speaker alone, as if outdoors.
    - **Cursor:** you choose. Show IR, then tap or drag where the window should end (the part used is
      shaded, and the readout gives the time and the lowest frequency it holds); let go, and every
      curve's response is worked out again for it. Show Resp. to see the result. It's kept.
    - **2, 5 or 10 ms:** fixed.
    - A window of T ms only holds the speaker's response down to about 1000 / T Hz (4 ms: 250 Hz).
      Below that the curve is dotted, and the line at the top says where. So: a gated curve for the
      midrange and treble, the room's for the bass. It applies to every curve kept (no need to
      measure again), and the impulse view shades the part used. The harmonics stay as they were.
    - For a gated measurement: the speaker at ear height, the microphone about a metre in front, both
      as far from walls and the floor as you can.
  - **Smoothing:** none, 1/48, 1/24, 1/12, 1/6 or 1/3 octave (tap to step through).
  - **H2 H3** shows or hides the harmonics of the curve chosen, with the **noise floor** (grey,
    dotted) as the 2nd harmonic would read it. Where H2 or H3 runs along it, that part is room noise,
    not distortion (measure louder to lift the sweep above it); the readout marks such a figure "<".
  - **Curves:** up to four on the screen (a fifth replaces the oldest), each in its own colour. Tap
    one to show it and choose it, tap the chosen one to hide it. **Hold one** for its details:
    - **Name, Speaker, Microphone, Notes** (an on-screen keyboard comes up). The speaker and microphone
      are remembered for the next measurement.
    - **Save** puts it on the SD card, in a folder `liza`, as three files named after it: `NAME.lzm`
      (Liza's own: everything, to load again), `NAME.txt` (the frequency response as text, which REW
      and spreadsheets import) and `NAME_ir.wav` (the impulse response, 48 kHz 32-bit float, which REW
      imports too). Saving under a name already there replaces it.
    - **Remove** takes it off the screen (tap twice); a saved copy stays on the card.
  - **Files** lists the measurements saved on the card (name, speaker, notes): choose one and **Load**
    it as a curve (with its details), or **Delete** it from the card (tap twice).
  - **Level** −50, −40, −30, −20 or −12 dBFS (tap to step through). Start low; go up if it says the sweep
    was too quiet.
  - The line at the top: the curve's output and level, the **arrival** (from the sweep leaving to it
    arriving, including the board's own few milliseconds), and how far the sweep was above the noise.
    It warns if the microphone clipped, or if the sweep was too quiet to use.
  - **Tap the graph** for a readout: the frequency, the level and the harmonics in % (with THD, the 2nd
    to 5th together).
  - The response is the first 500 ms after the sound arrives, so in a room it includes the room.
  - The microphone isn't calibrated: the Marantz's own bass roll-off and treble rise are in the curve.
- **The total level** (all the bands together) at the top right.
- **Response:** how the levels are smoothed. The button opens a choice of time constants: Fast
  (125 ms), 250 ms, 500 ms, Slow (1 s), 2 s, 5 s or 10 s, as on a sound level meter; or **Average**,
  a true average with every set counting the same, for as long as it runs. Its running time shows
  on the button ("Avg 1:23"), and Clear (or a new weighting or FFT size) starts it again. Useful with
  pink noise: the longer it runs, the steadier the curve.
- **Weighting:** Flat, A or C (IEC 61672).
- **Peaks** on or off, **Clear** them, **Freeze** the display, and the **Range**: 60, 90 or 120 dB
  (tap to step through).
- **Bands** (on the bars) or **Smoothing** (on the line), beside Range: the bars at 1/3 octave (the 31),
  1/6 (61) or 1/12 octave (121, 19.7 Hz to 20.2 kHz), the finer ones on the line's frequency scale; or
  the line's smoothing (above).
- **Analysis** (bottom right) opens a panel for the FFT's size and how often a new set is worked out:
  - **FFT size** 4096, 8192 or 16384 (the default): a bin every 11.7, 5.9 or 2.9 Hz at 48 kHz, each
    set looking at the last 85, 171 or 341 ms. Bigger shows finer detail (most of all in the bass) but
    follows changes more slowly.
  - **New sets** 23, 47, 94 or 188 a second (every 2048, 1024, 512 or 256 samples; 23 is the default).
    More makes the line and bars move more smoothly and the spectrogram scroll faster, for more work.
  - It shows the analysis's load on its core, measured, with the expected figure. Pairs expected over
    about half a core are greyed out (16384 can go to 47 a second, 8192 to 94, 4096 to 188).
- **Signal** (bottom right) opens the signal generator: **Play/Stop**; **pink noise**, **white noise**
  or a **sine** (at the 1/3-octave centres from 20 Hz to 20 kHz, a third or an octave at a time);
  the **level**, −40 to −6 dBFS (as the analyser reads it: noise has the RMS of a sine at that level,
  and is held at −12 at most so its peaks don't clip); and **Left**, **Right** or **Both**.
  It plays to the 7B's speaker connector (mono) and to a DAC on the P3 header (a PCM5102A, or an
  IQaudio DAC+ found on I2C), as in Humble. Changes fade over 20 ms, so nothing clicks. It always
  starts stopped. Start quiet: a loud tone, a high one most of all, can damage a speaker.
- The microphone's name, rate and bits; "No microphone" when there's none. Plug it in at any time.
- The settings are kept for next time.

Levels are dB from a full-scale sine (dBFS), not sound pressure: the microphone isn't calibrated.
The MPM-1000U isn't a measurement microphone either: it rolls off in the deep bass and rises in the
top octave, so read the ends as approximate.

## How it works
Every 2048 samples (43 ms at 48 kHz; or as set) the last 16384 (341 ms; or as set) are windowed (Hann)
and put through a real FFT, a bin every 2.9 Hz. Each band adds up the power of the bins inside its edges (fc × 2^±1/6),
sharing the bins on its edges, scaled so a full-scale sine reads 0 dB. Then the weighting, the
response's smoothing, and the peak hold. The analysis runs on the second core (Liza makes no sound,
so it has that core to itself); it reports its share of the core in the log once a minute.

## The parts
- `core/fft.c`: a real FFT in single precision (n real samples as n/2 complex ones).
- `core/meas.c`: the sweep, its deconvolution, the response and harmonics; `core/cfft.c`: a complex
  FFT for it. `main/measure.c`: a measurement on the board (plays, records, analyses).
- `core/mfile.c`: measurement files (save, load, list, the text and WAV exports). `main/sd.c`: the SD
  card (from Humble), mounted only while it's used.
- `core/ptest.c`: production testing (the reference from the standards, the checks, the test files
  and the log). `main/ui_prod.c`: its screens.
- `core/gen.c`: the signal generator. `main/audio_out.c`: the sound output (from Humble).
- `core/rta.c`: the bands, the line, the spectrogram's columns, weighting, smoothing and peak hold, fed by the microphone and read by the
  screen without locks.
- `core/pcm.c`: a microphone's PCM (16, 24 or 32-bit, any channels) to mono float.
- `main/`: the firmware. From Humble (and Sienna 16 before it): `board.c`, `usb_core.c`, `mic.c`
  (Espressif's `usb_host_uac` driver), `ui_kit.c`, `lv_mem_psram.c`. New: `analyser.c` (the analysis
  task) and `ui.c` (the screen).

## Building
ESP-IDF 5.5.5:

    idf.py set-target esp32p4
    idf.py build flash monitor

## Tests (on the PC)

    cd test
    cc -O2 -Wall -I../core rta_test.c ../core/rta.c ../core/fft.c ../core/pcm.c ../core/cal.c -lm -o rta_test && ./rta_test

Sines at band centres read 0 dB in their band; pink noise is flat (within 1.6 dB); white noise rises
3 dB an octave; A and C weighting; Fast and Slow; the average (and Clear); the peak hold; 44.1 kHz; the spectrogram's rows;
the line (a tone's level at its point, nothing an octave away); each FFT size and hop; PCM formats.

    cc -O2 -Wall -I../core gen_test.c ../core/gen.c ../core/rta.c ../core/fft.c ../core/cal.c -lm -o gen_test && ./gen_test

The generator: pink noise and a sine read their set level on the analyser; left only is left only;
switching on fades in; noise is held at −12 dBFS.

    cc -O2 -Wall -I../core meas_test.c ../core/meas.c ../core/cfft.c ../core/cal.c -lm -o meas_test && ./meas_test

The measurement, of a simulated speaker (5 ms away, −6 dB, a roll-off at 5 kHz, a known 2nd and 3rd
harmonic): its arrival, its response within 0.25 dB, H2 and H3 within 1 dB, the noise floor well
below; a clean system shows no harmonics and its impulse response is a clean spike; silence is too
quiet; the reverberation time of a synthetic room (0.5 s, then 0.25 s); gating (a speaker with a
reflection 3 ms later: found at 2.98 ms; the room's 10 dB ripple gone from the gated curve); smoothing.

    cc -O2 -Wall -I../core mfile_test.c ../core/mfile.c -lm -o mfile_test && ./mfile_test

The measurement files: saved and loaded back exactly; the text (one line a point) and the WAV; safe
names; the list, sorted; removing one takes its three files; a file that isn't one is refused.

    cc -O2 -Wall -I../core ptest_test.c ../core/ptest.c ../core/meas.c ../core/cfft.c ../core/cal.c -lm -o ptest_test && ./ptest_test

Production testing: three standards make a reference (they differ by 0.7 dB); a unit 1 dB quieter but
the same shape passes; 4 dB quieter fails on sensitivity; a 6 dB dip at 2.5 kHz and a 5 dB peak at
150 Hz fail on response, each named; a dip below the range checked is ignored; woofer polarity (a
two-way's impulse response: a good unit 0.3 ms later matches +1.00, the woofer or the whole speaker
reversed -1.00 and fails, the tweeter reversed is left to the response check, noise is unclear);
the test file and the log.

    cc -O2 -Wall -I../core cal_test.c ../core/cal.c ../core/meas.c ../core/cfft.c ../core/rta.c ../core/fft.c -lm -o cal_test && ./cal_test

The microphone's calibration: a UMIK-1 style file read onto the grid (between its points on a log
scale, flat past its ends; not one refused); a measurement and a gated one take the microphone's
level off at each frequency; the analyser's bands too.

## The plan
1. **Bars** (done).
2. **Spectrogram** (done).
3. **Line** (this): the FFT as a curve on a log scale, with a readout where you tap.
4. **Pink noise out** through the board's speaker connector or a DAC, for checking a room.
5. A microphone calibration file (if a measurement microphone such as the UMIK-1 is used).
