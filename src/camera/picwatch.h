// Does the camera give pictures at all? Its ID over I2C and a pipeline that
// came up do not say so: with the MIPI lanes on the wrong pins the sensor
// answers, its driver says "init success", and no picture ever comes in. The
// radio and the HUD run on, the ground's screen stays without video.
//
// Fed once a second with the count of the pictures that came in (it starts at
// 0 again with each pipeline). After PICWATCH_S seconds without one, the
// caller is told, and on a board that can have its camera on other lanes
// (camera/wiring.h) asked to try those: once there, once back, never after a
// picture has come, so a camera that worked is never moved.
#ifndef PICWATCH_H
#define PICWATCH_H

#define PICWATCH_S 3

typedef struct {
    long last;
    int secs, swaps;     // without a picture; wirings tried
    int seen;            // a picture has come since the start
    int none;            // no pictures now
} picwatch;

enum { PICWATCH_OK, PICWATCH_NONE, PICWATCH_CAME, PICWATCH_SWAP };

// count: -1 where it is not known (nothing is said or done then). can_swap:
// other lanes may be tried now. PICWATCH_NONE and _CAME once at each change.
static inline int picwatch_step(picwatch *p, long count, int can_swap) {
    if (count < 0) { p->secs = 0; return PICWATCH_OK; }
    const int came = count > 0 && count != p->last;
    p->last = count;
    if (came) {
        const int was_none = p->none;
        p->seen = 1;
        p->secs = p->none = 0;
        return was_none ? PICWATCH_CAME : PICWATCH_OK;
    }
    if (p->secs < PICWATCH_S) p->secs++;
    if (p->secs < PICWATCH_S) return PICWATCH_OK;
    if (!p->none) { p->none = 1; return PICWATCH_NONE; }
    if (!p->seen && can_swap && p->swaps < 2) {
        p->swaps++;
        p->secs = 0;
        return PICWATCH_SWAP;
    }
    return PICWATCH_OK;
}

// A new pipeline, or none (off for heat): the seconds and the count start again.
static inline void picwatch_restart(picwatch *p) { p->secs = 0; p->last = 0; }

#endif
