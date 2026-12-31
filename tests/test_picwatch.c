// A camera that answers and gives no pictures (camera/picwatch.h).
#include "camera/picwatch.h"
#include "check.h"

// n seconds of a count; the last thing said, and how many swaps were asked for.
static int run(picwatch *p, int n, long *count, int fps, int can_swap, int *swaps) {
    int last = PICWATCH_OK;
    for (int i = 0; i < n; i++) {
        *count += fps;
        const int r = picwatch_step(p, *count, can_swap);
        if (r != PICWATCH_OK) last = r;
        if (r == PICWATCH_SWAP) { ++*swaps; *count = 0; picwatch_restart(p); }
    }
    return last;
}

void test_picwatch(void) {
    long c = 0;
    int swaps = 0;

    // Pictures from the start: nothing is said, nothing is tried. Also at a
    // new pipeline, whose count starts again at 0 and may match the old one.
    picwatch a = { 0 };
    CHECK(run(&a, 100, &c, 60, 1, &swaps) == PICWATCH_OK && !swaps && !a.none);
    c = 0;
    CHECK(run(&a, 100, &c, 120, 1, &swaps) == PICWATCH_OK && !swaps);
    // They stop in use (a loose cable): said once, never moved to other lanes.
    CHECK(run(&a, 100, &c, 0, 1, &swaps) == PICWATCH_NONE && !swaps && a.none);
    CHECK(run(&a, 2, &c, 60, 1, &swaps) == PICWATCH_CAME && !a.none);

    // Never one: said after PICWATCH_S, then the other lanes, then back, and no more.
    picwatch b = { 0 };
    c = 0;
    CHECK(run(&b, PICWATCH_S - 1, &c, 0, 1, &swaps) == PICWATCH_OK);
    CHECK(run(&b, 1, &c, 0, 1, &swaps) == PICWATCH_NONE && !swaps);
    CHECK(run(&b, 1, &c, 0, 1, &swaps) == PICWATCH_SWAP && swaps == 1);
    CHECK(run(&b, 1000, &c, 0, 1, &swaps) == PICWATCH_SWAP && swaps == 2 && b.none);

    // Pictures on the other lanes: it stays there.
    picwatch d = { 0 };
    c = 0; swaps = 0;
    run(&d, PICWATCH_S + 1, &c, 0, 1, &swaps);
    CHECK(swaps == 1);
    CHECK(run(&d, 1000, &c, 100, 1, &swaps) == PICWATCH_CAME && swaps == 1 && !d.none);

    // Armed: said, not tried; tried once disarmed.
    picwatch e = { 0 };
    c = 0; swaps = 0;
    CHECK(run(&e, 100, &c, 0, 0, &swaps) == PICWATCH_NONE && !swaps);
    CHECK(run(&e, 1, &c, 0, 1, &swaps) == PICWATCH_SWAP);

    // Not counted on this board: silence.
    picwatch f = { 0 };
    for (int i = 0; i < 100; i++) CHECK(picwatch_step(&f, -1, 1) == PICWATCH_OK);
    CHECK(!f.none);
}
