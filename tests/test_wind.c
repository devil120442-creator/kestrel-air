// The microphone's wind filter (audio/wind.c): rumble is cut as far as it
// needs, the motors' sound is left, and the cutoff comes back down.
#include "check.h"

#include <math.h>
#include <stdint.h>

#include "audio/wind.h"

// A made-up microphone: two motor tones (a prop's turn and its blades), and
// wind - noise that falls away upwards, 6 dB an octave from 60 Hz and 12 from
// 600 Hz - `rumble` times as loud.
struct mic { uint32_t seed; double lp1, lp2; long t; };
static const double kTurn = 300.0, kBlades = 600.0;   // the motor tones' sizes: 474 together
static const double kRumble = 5223.0;                // the noise, brought to their loudness
static double noise(struct mic *m) {
    m->seed = m->seed * 1664525u + 1013904223u;
    return (double)(int32_t)m->seed / 2147483648.0;
}
static int16_t mic_sample(struct mic *m, double motors, double rumble) {
    m->lp1 += (noise(m) - m->lp1) * (2.0 * M_PI * 60.0 / WIND_RATE);
    m->lp2 += (m->lp1 - m->lp2) * (1.0 - exp(-2.0 * M_PI * 600.0 / WIND_RATE));
    const double t = (double)m->t++ / WIND_RATE;
    double v = motors * (kTurn * sin(2.0 * M_PI * 450.0 * t) + kBlades * sin(2.0 * M_PI * 1350.0 * t));
    v += rumble * m->lp2 * kRumble;
    return v > 32767 ? 32767 : v < -32768 ? -32768 : (int16_t)v;
}
// How much of a tone at hz is in pcm (its amplitude).
static double tone(const int16_t *pcm, int n, double hz, long t0) {
    double re = 0, im = 0;
    for (int i = 0; i < n; i++) {
        const double p = 2.0 * M_PI * hz * (double)(t0 + i) / WIND_RATE;
        re += pcm[i] * cos(p);
        im += pcm[i] * sin(p);
    }
    return 2.0 * sqrt(re * re + im * im) / n;
}
static double rms(const int16_t *pcm, int n) {
    double s = 0;
    for (int i = 0; i < n; i++) s += (double)pcm[i] * pcm[i];
    return sqrt(s / n);
}
// `seconds` of that microphone through the filter; the last second is kept
// in in/out (before and after it).
static void run(struct wind_filter *w, struct mic *m, int seconds, double motors, double rumble, int16_t *in,
                int16_t *out, long *t0) {
    for (int s = 0; s < seconds; s++) {
        *t0 = m->t;
        for (int i = 0; i < WIND_RATE; i++) in[i] = out[i] = mic_sample(m, motors, rumble);
        for (int i = 0; i < WIND_RATE; i += 80) wind_run(w, out + i, 80);   // as the capture hands it over
    }
}

void test_wind(void) {
    static int16_t in[WIND_RATE], out[WIND_RATE];
    struct wind_filter w;
    struct mic m = { 12345u, 0, 0, 0 };
    long t0;

    // Motors, still air: the cutoff stays at its lowest and the tones pass whole.
    wind_reset(&w);
    run(&w, &m, 3, 1.0, 0.0, in, out, &t0);
    CHECK(wind_hz(&w) == WIND_MIN_HZ);
    CHECK(fabs(tone(out, WIND_RATE, 450.0, t0) / kTurn - 1.0) < 0.02);
    CHECK(fabs(tone(out, WIND_RATE, 1350.0, t0) / kBlades - 1.0) < 0.02);
    // (the made-up wind at 1 is as loud as the motors)
    run(&w, &m, 2, 0.0, 1.0, in, out, &t0);
    CHECK(fabs(rms(in, WIND_RATE) / sqrt((kTurn * kTurn + kBlades * kBlades) / 2.0) - 1.0) < 0.15);
    wind_reset(&w);

    // Wind comes up, ten times as loud as the motors: within a second the cutoff
    // is well up, then at its highest; most of the wind is gone (what is left
    // of it is as high as the motors are), and the motors are still there -
    // the blades whole, the prop's turn nearly.
    run(&w, &m, 1, 1.0, 10.0, in, out, &t0);
    CHECK(wind_hz(&w) > 200);
    run(&w, &m, 4, 1.0, 10.0, in, out, &t0);
    const int held = wind_hz(&w);
    CHECK(held == WIND_MAX_HZ);
    CHECK(rms(in, WIND_RATE) > 3000.0);                   // (the wind is what was loud)
    CHECK(rms(out, WIND_RATE) < rms(in, WIND_RATE) / 3.5);
    CHECK(fabs(tone(out, WIND_RATE, 1350.0, t0) / kBlades - 1.0) < 0.06);
    CHECK(tone(out, WIND_RATE, 450.0, t0) / kTurn > 0.7);
    // ... and it does not pump: a steady wind holds it within a few Hz.
    run(&w, &m, 5, 1.0, 10.0, in, out, &t0);
    CHECK(wind_hz(&w) >= held - 25 && wind_hz(&w) <= held + 25);

    // A lighter wind gets less of a cut, by how much of it there is: wind
    // half as loud as the motors a little, as loud as them about half the way.
    struct wind_filter light;
    struct mic m2 = { 777u, 0, 0, 0 };
    wind_reset(&light);
    run(&light, &m2, 6, 1.0, 0.5, in, out, &t0);
    const int breeze = wind_hz(&light);
    CHECK(breeze > WIND_MIN_HZ + 20 && breeze < 220);
    run(&light, &m2, 6, 1.0, 1.0, in, out, &t0);
    CHECK(wind_hz(&light) > breeze + 40 && wind_hz(&light) < 330);
    CHECK(rms(out, WIND_RATE) < 1.1 * sqrt((kTurn * kTurn + kBlades * kBlades) / 2.0));   // little but the motors left

    // A voice over a steady wind - a tone in syllables - does not make the
    // cutoff breathe: it stays within a few tens of Hz.
    {
        struct wind_filter v;
        struct mic m3 = { 4242u, 0, 0, 0 };
        wind_reset(&v);
        int lo = 9999, hi = 0;
        for (int s = 0; s < 14; s++) {
            for (int i = 0; i < WIND_RATE; i++) {
                const long t = m3.t;
                double x = mic_sample(&m3, 0.0, 1.0);
                if ((t / 2000) % 2) x += 1500.0 * sin(2.0 * M_PI * 900.0 * (double)t / WIND_RATE);   // 250 ms on, 250 ms off
                out[i] = (int16_t)x;
            }
            for (int i = 0; i < WIND_RATE; i += 80) {
                wind_run(&v, out + i, 80);
                if (s >= 8) { if (wind_hz(&v) < lo) lo = wind_hz(&v); if (wind_hz(&v) > hi) hi = wind_hz(&v); }
            }
        }
        CHECK(lo > WIND_MIN_HZ && hi - lo < 45);
    }

    // The wind drops: back at the lowest within a few seconds.
    run(&w, &m, 7, 1.0, 0.0, in, out, &t0);
    CHECK(wind_hz(&w) == WIND_MIN_HZ);
    CHECK(fabs(tone(out, WIND_RATE, 450.0, t0) / kTurn - 1.0) < 0.02);

    // Nothing at all: silence stays silence, the cutoff at its lowest.
    run(&w, &m, 2, 0.0, 0.0, in, out, &t0);
    CHECK(wind_hz(&w) == WIND_MIN_HZ && rms(out, WIND_RATE) < 1.0);

    // An overloaded microphone: the result stays within 16 bits.
    wind_reset(&w);
    for (int i = 0; i < WIND_RATE; i++) out[i] = (i / 37) % 2 ? 32767 : -32768;
    wind_run(&w, out, WIND_RATE);
    // (a sum past 16 bits that wrapped would come out with the other sign)
    int ok = 1;
    for (int i = 37; i < WIND_RATE; i += 37) if (((i / 37) % 2 ? 1 : -1) * (int)out[i] <= 0) ok = 0;
    CHECK(ok && rms(out, WIND_RATE) > 10000.0);
}
