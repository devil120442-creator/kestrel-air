// SPDX-License-Identifier: GPL-3.0-only
// The microphone's wind filter: audio/wind.h has what it does and why.
#include "audio/wind.h"

#include <math.h>
#include <string.h>

#define SUB_HZ    100.0   // the rumble: what comes under this, where neither motors nor voices are
#define REST_HZ   500.0   // the rest: what comes over this
#define LOW_DB    (-8.0)  // the rumble this far under the rest: the least cut ...
#define HIGH_DB   12.0    // ... this far over it: the most; and evenly between
#define UP_HZ     5.0     // a look: up by at most this (the whole range in 0.6 s)
#define DOWN_HZ   1.0     // ... down by at most this (3 s)
#define QUIET     (60.0 * 60.0)   // rumble under this (-55 dB of full scale) is no wind at all
#define REST_MIN  (20.0 * 20.0)   // ... and a rest under this is taken as this
// The powers' memories. The rumble's comes up in 0.1 s and goes in half a second:
// it is noise, and its bursts are what counts. The rest's is two seconds
// long, so that speech, or a motor blipped, does not make the cutoff breathe.
#define SUB_UP    (1.0 / 800.0)
#define SUB_DOWN  (1.0 / 4000.0)
#define REST_MEM  (1.0 / 16000.0)

// A Butterworth section at hz, high-pass or low-pass, with the Q of its place
// in the filter's order.
static void section(struct wind_biquad *s, double hz, double q, int high_pass) {
    const double k = tan(M_PI * hz / WIND_RATE), norm = 1.0 / (1.0 + k / q + k * k);
    if (high_pass) { s->b0 = norm; s->b1 = -2.0 * norm; s->b2 = norm; }
    else           { s->b0 = k * k * norm; s->b1 = 2.0 * s->b0; s->b2 = s->b0; }
    s->a1 = 2.0 * (k * k - 1.0) * norm;
    s->a2 = (1.0 - k / q + k * k) * norm;
}

static inline double step(struct wind_biquad *s, double x) {
    const double y = s->b0 * x + s->b1 * s->x1 + s->b2 * s->x2 - s->a1 * s->y1 - s->a2 * s->y2;
    s->x2 = s->x1; s->x1 = x;
    s->y2 = s->y1; s->y1 = y;
    return y;
}

// The high-pass at w->hz: a fourth-order Butterworth's two sections. Their
// memory is of samples in and out, not of the coefficients: a cutoff that
// moves a few Hz at a time moves without a click.
static void set_cut(struct wind_filter *w) {
    section(&w->cut[0], w->hz, 0.54119610, 1);
    section(&w->cut[1], w->hz, 1.30656296, 1);
}

void wind_reset(struct wind_filter *w) {
    memset(w, 0, sizeof(*w));
    w->hz = WIND_MIN_HZ;
    set_cut(w);
    section(&w->low, SUB_HZ, 0.70710678, 0);
    section(&w->high, REST_HZ, 0.70710678, 1);
}

// Where the cutoff should be for the rumble and the rest as they are.
static double wanted(const struct wind_filter *w) {
    if (w->e_low <= QUIET) return WIND_MIN_HZ;
    const double db = 10.0 * log10(w->e_low / (w->e_high > REST_MIN ? w->e_high : REST_MIN));
    if (db <= LOW_DB) return WIND_MIN_HZ;
    if (db >= HIGH_DB) return WIND_MAX_HZ;
    return WIND_MIN_HZ + (WIND_MAX_HZ - WIND_MIN_HZ) * (db - LOW_DB) / (HIGH_DB - LOW_DB);
}

void wind_run(struct wind_filter *w, int16_t *pcm, int n) {
    for (int i = 0; i < n; i++) {
        // Judged by what comes in, not by what is left: the cut does not
        // change what it is judged by.
        const double lo = step(&w->low, pcm[i]), hi = step(&w->high, pcm[i]);
        w->e_low += (lo * lo - w->e_low) * (lo * lo > w->e_low ? SUB_UP : SUB_DOWN);
        w->e_high += (hi * hi - w->e_high) * REST_MEM;
        const double y = step(&w->cut[1], step(&w->cut[0], pcm[i]));
        // (rounded by hand: the units' C library has no lrint)
        pcm[i] = y >= 32767.0 ? 32767 : y <= -32768.0 ? -32768 : (int16_t)(y < 0 ? y - 0.5 : y + 0.5);
        if (++w->n < WIND_BLOCK) continue;
        w->n = 0;
        const double want = wanted(w);
        double hz = w->hz;
        if (want > hz) hz = want - hz > UP_HZ ? hz + UP_HZ : want;
        else if (want < hz) hz = hz - want > DOWN_HZ ? hz - DOWN_HZ : want;
        if (hz != w->hz) { w->hz = hz; set_cut(w); }
    }
}
