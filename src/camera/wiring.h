// Where a sensor's MIPI lanes arrive: the receiver's device (VI's as well), how
// it divides its four lanes (0: all to device 0; 1: 0 and 2 to device 0, 1 and
// 3 to device 1) and the lane each of the sensor's comes in on.
//
// The Lites' two-lane cameras are on device 1. The GT Pro 4W has its own
// four-lane PS5280 on 0,2,1,3, so a two-lane camera on that connector is on 0
// and 2: stock 17.5.16 moves the OS02K10's there on this board revision (17).
// It leaves the device at 1, whose lanes those are not (HiSilicon's driver,
// mipi_rx_check_lane_valid): ours is 0.
//
// The Nexus X5 (board type 4722) has it either way, by its board version: stock
// 18.21.17 (uav_ar_sys_init) puts the OS02K10 on lanes 0,2 of device 0 on
// version 17 and on the Lite's 1,3 of device 1 on any other. On the wrong ones
// its registers answer and no picture ever comes in (bench, a version 17 unit).
#ifndef WIRING_H
#define WIRING_H

#include <stdio.h>

typedef struct { int dev, hs_mode; short lanes[4]; } camera_wiring;

#define WIRING_LITE { 1, 1, { 1, 3, -1, -1 } }

static inline camera_wiring wiring_of(int on_dev0, int four_lanes) {
    static const camera_wiring lite = WIRING_LITE, gt4 = { 0, 0, { 0, 2, 1, 3 } }, gt2 = { 0, 1, { 0, 2, -1, -1 } };
    return !on_dev0 ? lite : four_lanes ? gt4 : gt2;
}

// On device 0 on this board? board_ver: 16 or 17, 0 where it is not known - a
// Nexus X5 is then taken as a 17, the one that has been on the bench.
#define WIRING_NEXUS 4722
static inline int wiring_on_dev0(int gt_pro, int board_type, int board_ver) {
    return gt_pro || (board_type == WIRING_NEXUS && board_ver != 16);
}

// The other place a two-lane camera can be (camera/picwatch.h).
static inline camera_wiring wiring_swapped(camera_wiring w) { return wiring_of(w.dev == 1, 0); }

// "dev,mode,l0,l1,l2,l3"; 0, and w as it was, when it is not that.
static inline int wiring_parse(const char *t, camera_wiring *w) {
    camera_wiring v;
    if (sscanf(t, "%d,%d,%hd,%hd,%hd,%hd", &v.dev, &v.hs_mode, &v.lanes[0], &v.lanes[1], &v.lanes[2], &v.lanes[3]) != 6) return 0;
    if (v.dev < 0 || v.dev > 1 || v.hs_mode < 0 || v.hs_mode > 1) return 0;
    for (int i = 0; i < 4; i++) if (v.lanes[i] < -1 || v.lanes[i] > 3) return 0;
    *w = v;
    return 1;
}

#endif
