// Where the camera's MIPI lanes are on each board (camera/wiring.h).
#include "camera/wiring.h"
#include "check.h"

static int is(camera_wiring w, int dev, int hs, int a, int b, int c, int d) {
    return w.dev == dev && w.hs_mode == hs && w.lanes[0] == a && w.lanes[1] == b && w.lanes[2] == c && w.lanes[3] == d;
}

void test_wiring(void) {
    CHECK(is(wiring_of(0, 0), 1, 1, 1, 3, -1, -1));    // a Lite
    CHECK(is(wiring_of(1, 1), 0, 0, 0, 2, 1, 3));      // the GT Pro's own camera
    CHECK(is(wiring_of(1, 0), 0, 1, 0, 2, -1, -1));    // a Lite's camera on it
    // Split 2+2, a lane is its own device's: 0 and 2 device 0's, 1 and 3 device 1's.
    for (int gt = 0; gt < 2; gt++) {
        const camera_wiring w = wiring_of(gt, 0);
        for (int i = 0; i < 2; i++) CHECK((w.lanes[i] & 1) == w.dev);
    }
    // The Nexus X5 by its board version, as stock; the others whatever it is.
    CHECK(wiring_on_dev0(0, 4722, 17) && !wiring_on_dev0(0, 4722, 16));
    CHECK(wiring_on_dev0(0, 4722, 0));                 // not known: as before
    for (int v = 0; v <= 17; v++) {
        CHECK(!wiring_on_dev0(0, 482, v) && !wiring_on_dev0(0, 472, v));
        CHECK(wiring_on_dev0(1, 4861, v));
    }
    CHECK(is(wiring_swapped(wiring_of(0, 0)), 0, 1, 0, 2, -1, -1));
    CHECK(is(wiring_swapped(wiring_of(1, 0)), 1, 1, 1, 3, -1, -1));
    camera_wiring w = wiring_of(1, 0);
    CHECK(wiring_parse("1,1,1,3,-1,-1", &w) && is(w, 1, 1, 1, 3, -1, -1));
    CHECK(!wiring_parse("0,1,0,2", &w) && !wiring_parse("2,1,0,2,-1,-1", &w) && !wiring_parse("0,0,0,4,1,3", &w));
    CHECK(is(w, 1, 1, 1, 3, -1, -1));
}
