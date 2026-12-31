#pragma once
// Ours: the frequency Anti-Flicker gives the vendor's auto exposure
// (camera/image.c), apart from it so it is tested without a camera
// (tests/test_antiflicker.c).

// The longest exposure the AE can reach, us: the longest of the tuning's route
// and the Max Exposure on it (0: none), and what a frame leaves. The sensors
// keep up to ten lines of a frame, and a camera locked to a screen runs up to
// 0.3% over its rate: 3% covers both.
static inline unsigned antiflicker_longest_us(unsigned route_us, unsigned cap_us, int fps) {
    unsigned us = fps > 0 ? 970000u / (unsigned)fps : 0;
    if (route_us && (!us || route_us < us)) us = route_us;
    if (cap_us && (!us || cap_us < us)) us = cap_us;
    return us;
}

// The frequency to set for hz mains: hz itself where its half-period fits in
// the longest exposure. Where it does not (60 Hz at 120 fps; 50 Hz at 60 and
// 100 fps, whose tunings stop at 8.9 ms) the AE holds the longest exposure and
// never lets go of it: going outside, the picture is white and stays white. So
// it gets the lowest one whose half-period fits, which keeps the exposure as
// near to the mains' as it can be. 0: none fits (the field is 8 bits), off.
static inline int antiflicker_hz_for(int hz, unsigned longest_us) {
    if (hz <= 0 || !longest_us) return hz > 0 ? hz : 0;
    const unsigned fit = (500000u + longest_us - 1) / longest_us;
    if (fit <= (unsigned)hz) return hz;
    return fit <= 255 ? (int)fit : 0;
}
