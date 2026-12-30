// SPDX-License-Identifier: GPL-3.0-only
// The microphone's wind filter (KA_CMD_AUDIO, bit 1): a high-pass before the
// sound is encoded, whose cutoff follows the wind.
//
// Wind on a microphone is rumble: noise that is loudest at the bottom and
// falls away upwards, most of it under 200-300 Hz. Motors and props sound
// above that, in tones (a prop at 20000 rpm turns at 330 Hz, its three
// blades pass at 1 kHz). So the cut is no higher than the rumble needs.
//
// How much there is, is read under 100 Hz, where neither motors nor voices
// are, and weighed against all that comes over 500 Hz: WIND_MIN_HZ while the
// rumble is 8 dB under the rest or less, WIND_MAX_HZ from 12 dB over it, and
// evenly between. Up quickly (the whole range in 0.6 s), down slowly (3 s);
// and the rest is taken over a couple of seconds, so that a voice, or a
// motor blipped, does not make the cutoff breathe.
//
// A room's own rumble is cut the same way: a quiet room is all rumble to a
// microphone, and with nothing else to hear the cutoff is at its highest.
//
// It is before the encoder because G.726 spends its steps on what is
// loudest: rumble left in costs the motors their detail, on top of itself.
//
// What it cannot do: a gust that overloads the microphone is distorted at
// every pitch, and wind fast enough to hiss reaches up among the motors.
#pragma once
#include <stdint.h>

#define WIND_MIN_HZ 100
#define WIND_MAX_HZ 400
#define WIND_RATE   8000
#define WIND_BLOCK  80     // the cutoff is looked at each 10 ms

struct wind_biquad { double b0, b1, b2, a1, a2, x1, x2, y1, y2; };

struct wind_filter {
    double hz;                      // the cutoff now
    struct wind_biquad cut[2];      // the high-pass: 24 dB an octave under it
    struct wind_biquad low, high;   // what comes in under 100 Hz, and over 500 Hz
    double e_low, e_high;           // ... their power
    int n;                          // samples since the cutoff was looked at
};

void wind_reset(struct wind_filter *w);
// n samples (8 kHz, 16 bit, mono), filtered in place.
void wind_run(struct wind_filter *w, int16_t *pcm, int n);
static inline int wind_hz(const struct wind_filter *w) { return (int)(w->hz + 0.5); }
