#include <string.h>

#include "check.h"
#include "unit/fcpoll.h"

// Ten seconds of slots, counted: how often each command is asked, and its longest gap.
static int run(fcpoll_t *p, int count[256], int gap_max[256], int armed) {
    int last[256];
    memset(last, -1, sizeof(last));
    memset(count, 0, 256 * sizeof(int));
    memset(gap_max, 0, 256 * sizeof(int));
    const int slots = 10 * fcpoll_slots(p);
    for (int slot = 0; slot < slots; slot++) {
        uint8_t c = fcpoll_next(p, armed);
        count[c]++;
        if (last[c] >= 0 && slot - last[c] > gap_max[c]) gap_max[c] = slot - last[c];
        last[c] = slot;
    }
    return slots;
}

static void fc_imu_table(void) {
    fcpoll_t p;
    int count[256], gap_max[256];
    // Without a camera IMU, by default: the FC's 50 a second, the rest as they were, the
    // sticks 9 and the mode ranges 1 in their ten - 90 slots a second, one every 11.1 ms - and the IMU evenly (never more
    // than 2 slots, 22 ms, apart).
    fcpoll_init(&p, FCPOLL_FC_IMU_HZ, FCPOLL_FC_ACC_HZ, 0);
    CHECK(FCPOLL_FC_IMU_HZ == 50 && fcpoll_slots(&p) == 90 && fcpoll_slot_us(&p) == 11111);
    int slots = run(&p, count, gap_max, 0);
    CHECK(count[FCP_MSP_RAW_IMU] == 500);
    CHECK(gap_max[FCP_MSP_RAW_IMU] <= 2);
    CHECK(count[FCP_MSP_STATUS] == 100 && count[FCP_MSP_BATTERY_STATE] == 40);
    CHECK(count[FCP_MSP_FC_VERSION] == 10 && count[FCP_MSP_FC_VARIANT] == 10);
    CHECK(gap_max[FCP_MSP_STATUS] <= 11);           // 10 a second: 122 ms at most
    CHECK(count[FCP_MSP_RC] == 90 && gap_max[FCP_MSP_RC] <= 20);
    CHECK(count[FCP_MSP_MODE_RANGES] == 10);
    CHECK(count[108] == 0);
    int total = 0;
    for (int i = 0; i < 256; i++) total += count[i];
    CHECK(total == slots);
    // Racing the AR gates: the FC's gyro 75 a second, evenly (never more than 3 slots, 21 ms,
    // apart), GPS 20, attitude 15, height 10 - 142 requests a second, under the 149 of a unit
    // with a camera IMU - and the sticks' ten slots, empty in the air.
    fcpoll_init(&p, FCPOLL_FC_IMU_HZ, FCPOLL_FC_ACC_HZ, 1);
    CHECK(fcpoll_slots(&p) == 152 && fcpoll_slots(&p) < FCPOLL_SLOTS_PER_SEC_AR + FCPOLL_FC_ACC_HZ);
    run(&p, count, gap_max, 0);
    CHECK(count[FCP_MSP_RAW_IMU] == 750 && gap_max[FCP_MSP_RAW_IMU] <= 3);
    CHECK(count[FCP_MSP_ATTITUDE] == 150 && count[FCP_MSP_RAW_GPS] == 200 && count[FCP_MSP_ALTITUDE] == 100);
    CHECK(count[FCP_MSP_STATUS] == 100 && count[FCP_MSP_FC_VARIANT] == 10);
    CHECK(count[FCP_MSP_RC] == 90 && count[FCP_MSP_MODE_RANGES] == 10);   // the ground's menu still has the sticks
    fcpoll_init(&p, 100, 0, 1);   // asked for more often than that: as asked
    CHECK(fcpoll_slots(&p) == 177);
    // --fc-imu-hz 20: 60 slots a second, the IMU never more than 4 slots (67 ms) apart.
    fcpoll_init(&p, 20, 0, 0);
    CHECK(fcpoll_slots(&p) == 60 && fcpoll_slot_us(&p) == 16666);
    run(&p, count, gap_max, 0);
    CHECK(count[FCP_MSP_RAW_IMU] == 200 && gap_max[FCP_MSP_RAW_IMU] <= 4);
    CHECK(count[FCP_MSP_STATUS] == 100);
    // Capped at 100 a second.
    fcpoll_init(&p, 250, 0, 0);
    CHECK(fcpoll_slots(&p) == 140);
}

// Armed, the sticks and the mode ranges are never asked for and their slots stay empty: the rest keep
// their counts and their spacing.
static void armed_table(void) {
    fcpoll_t p;
    int count[256], gap_max[256];
    fcpoll_init(&p, 0, 0, 0);
    int slots = run(&p, count, gap_max, 1);
    CHECK(slots == 10 * FCPOLL_SLOTS_PER_SEC);
    CHECK(count[FCP_MSP_RC] == 0 && count[FCP_MSP_MODE_RANGES] == 0 && count[0] == 100);
    CHECK(count[FCP_MSP_STATUS] == 140 && gap_max[FCP_MSP_STATUS] <= 6);
    CHECK(count[FCP_MSP_BATTERY_STATE] == 60);
    fcpoll_init(&p, FCPOLL_FC_IMU_HZ, FCPOLL_FC_ACC_HZ, 0);
    run(&p, count, gap_max, 1);
    CHECK(count[FCP_MSP_RC] == 0 && count[FCP_MSP_MODE_RANGES] == 0 && count[0] == 100);
    CHECK(count[FCP_MSP_RAW_IMU] == 500 && gap_max[FCP_MSP_RAW_IMU] <= 2);
    // Racing the AR gates, armed: no sticks either, the rest at their rates.
    fcpoll_init(&p, FCPOLL_FC_IMU_HZ, FCPOLL_FC_ACC_HZ, 1);
    run(&p, count, gap_max, 1);
    CHECK(count[FCP_MSP_RC] == 0 && count[FCP_MSP_MODE_RANGES] == 0 && count[0] == 100);
    CHECK(count[FCP_MSP_RAW_IMU] == 750 && count[FCP_MSP_ATTITUDE] == 150);
}

// With the camera's IMU, the flight controller's as well (the AR gates' accelerometer):
// 50 a second on top of the 109 others, evenly (never more than 5 slots, 31 ms, apart).
static void cam_and_fc_acc(void) {
    fcpoll_t p;
    int count[256], gap_max[256];
    // Not racing: the flight controller's IMU is not asked for, whatever --fc-acc-hz says.
    fcpoll_init(&p, 0, FCPOLL_FC_ACC_HZ, 0);
    CHECK(fcpoll_slots(&p) == FCPOLL_SLOTS_PER_SEC);
    fcpoll_init(&p, 0, FCPOLL_FC_ACC_HZ, 1);
    CHECK(FCPOLL_FC_ACC_HZ == 50 && fcpoll_slots(&p) == FCPOLL_SLOTS_PER_SEC_AR + 50);
    run(&p, count, gap_max, 0);
    CHECK(count[FCP_MSP_RAW_IMU] == 500 && gap_max[FCP_MSP_RAW_IMU] <= 5);
    CHECK(count[FCP_MSP_RAW_GPS] == 200 && count[FCP_MSP_ATTITUDE] == 200 && count[FCP_MSP_ALTITUDE] == 200);
    CHECK(count[FCP_MSP_STATUS] == 140 && gap_max[FCP_MSP_RAW_GPS] <= 10);   // 20 a second: 63 ms at most
    fcpoll_init(&p, 0, 250, 1);   // capped at 100
    CHECK(fcpoll_slots(&p) == FCPOLL_SLOTS_PER_SEC_AR + 100);
}

void test_fcpoll(void) {
    fc_imu_table();
    cam_and_fc_acc();
    fcpoll_t p;
    // Not racing: the rates stock-like grounds have always had.
    {
        int count[256], gap_max[256];
        fcpoll_init(&p, 0, 0, 0);
        CHECK(fcpoll_slots(&p) == FCPOLL_SLOTS_PER_SEC);
        run(&p, count, gap_max, 0);
        CHECK(count[FCP_MSP_STATUS] == 140 && count[FCP_MSP_RAW_GPS] == 50 && count[FCP_MSP_ALTITUDE] == 60);
        CHECK(count[FCP_MSP_ATTITUDE] == 0 && count[FCP_MSP_RAW_IMU] == 0);
    }
    // Racing the AR gates.
    fcpoll_init(&p, 0, 0, 1);
    CHECK(fcpoll_slots(&p) == FCPOLL_SLOTS_PER_SEC_AR);
    int count[256] = { 0 }, last[256], gap_max[256] = { 0 };
    memset(last, -1, sizeof(last));
    // Ten seconds of slots.
    for (int slot = 0; slot < 10 * FCPOLL_SLOTS_PER_SEC_AR; slot++) {
        uint8_t c = fcpoll_next(&p, 0);
        count[c]++;
        if (last[c] >= 0 && slot - last[c] > gap_max[c]) gap_max[c] = slot - last[c];
        last[c] = slot;
    }
    // Each as often as its row says, over ten seconds.
    CHECK(count[FCP_MSP_STATUS] == 140);
    CHECK(count[FCP_MSP_RC] == 90 && gap_max[FCP_MSP_RC] <= 24);   // 220 ms at most, over the mode ranges' slot
    CHECK(count[FCP_MSP_MODE_RANGES] == 10);
    CHECK(count[FCP_MSP_BATTERY_STATE] == 60 && count[FCP_MSP_ALTITUDE] == 200);
    CHECK(count[FCP_MSP_RAW_GPS] == 200 && count[FCP_MSP_COMP_GPS] == 50);
    CHECK(count[FCP_MSP_ANALOG] == 40 && count[FCP_MSP_BOXIDS] == 40);
    CHECK(count[FCP_MSP_FC_VERSION] == 30 && count[FCP_MSP_FC_VARIANT] == 30);
    CHECK(count[FCP_MSP_ATTITUDE] == 200);          // the AR gates' level and north
    CHECK(gap_max[FCP_MSP_RAW_GPS] <= 7);           // 20 a second: 64 ms at most
    CHECK(count[FCP_MSP_RAW_IMU] == 0);             // nor the FC's IMU: the camera has one
    // Spread: status (14 a second) is never more than 12 slots (110 ms) apart, battery (6
    // a second, every 167 ms on average) not more than 23 (211 ms).
    CHECK(gap_max[FCP_MSP_STATUS] <= 12);
    CHECK(gap_max[FCP_MSP_BATTERY_STATE] <= 23);
    // Nothing else is ever asked.
    int total = 0;
    for (int i = 0; i < 256; i++) total += count[i];
    CHECK(total == 10 * FCPOLL_SLOTS_PER_SEC_AR);
    CHECK(count[0] == 0);                           // disarmed, every slot asks something
    armed_table();
}
