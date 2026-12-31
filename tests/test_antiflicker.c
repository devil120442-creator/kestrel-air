#include "camera/antiflicker.h"
#include "check.h"

// The frequency set for hz mains, by the tuning's longest exposure, the Max
// Exposure and the frame rate.
static int set(int hz, unsigned route, unsigned cap, int fps) {
    return antiflicker_hz_for(hz, antiflicker_longest_us(route, cap, fps));
}

void test_antiflicker(void) {
    // It fits: the mains' own.
    CHECK(set(60, 8888, 0, 60) == 60 && set(60, 8888, 0, 100) == 60 && set(60, 10000, 0, 50) == 60);
    CHECK(set(50, 10000, 0, 50) == 50 && set(50, 16666, 0, 60) == 50);
    // 60 Hz at 120 fps, 50 Hz where the tuning stops at 8888 us: the next that fits.
    CHECK(set(60, 8888, 0, 120) == 62 && set(50, 8888, 0, 120) == 62);
    CHECK(set(50, 8888, 0, 60) == 57 && set(50, 8888, 0, 100) == 57);
    CHECK(set(60, 8888, 0, 144) == 75);
    // A Max Exposure under the half-period; one over it changes nothing.
    CHECK(set(60, 8888, 4000, 100) == 125 && set(60, 8888, 8500, 100) == 60);
    CHECK(set(50, 8888, 1000, 100) == 0);
    CHECK(set(0, 8888, 0, 120) == 0 && set(0, 8888, 4000, 60) == 0);
    CHECK(set(60, 0, 0, 0) == 60);   // nothing known
    // Everywhere: never a half-period longer than the AE can reach, never one
    // longer than the mains', and no further from it than one step.
    static const int rates[] = { 50, 60, 100, 120, 144 };
    static const unsigned routes[] = { 8888, 10000, 16666, 20000, 33333 };
    int bad = 0;
    for (unsigned r = 0; r < 5; r++)
        for (unsigned t = 0; t < 5; t++)
            for (unsigned cap = 0; cap <= 12000; cap += 125)
                for (int hz = 50; hz <= 60; hz += 10) {
                    const unsigned top = antiflicker_longest_us(routes[t], cap, rates[r]);
                    const int f = antiflicker_hz_for(hz, top);
                    if (top > routes[t] || (cap && top > cap) || top * (unsigned)rates[r] > 970000u) bad++;
                    if (!f) { if (top * 255u >= 500000u) bad++; continue; }
                    if (f < hz || 500000u > top * (unsigned)f) bad++;
                    if (f > hz && 500000u <= top * (unsigned)(f - 1)) bad++;
                }
    CHECK(bad == 0);
}
