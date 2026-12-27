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
    fcpoll_init(&p, FCPOLL_FC_IMU_HZ);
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
    // --fc-imu-hz 20: 60 slots a second, the IMU never more than 4 slots (67 ms) apart.
    fcpoll_init(&p, 20);
    CHECK(fcpoll_slots(&p) == 60 && fcpoll_slot_us(&p) == 16666);
    run(&p, count, gap_max, 0);
    CHECK(count[FCP_MSP_RAW_IMU] == 200 && gap_max[FCP_MSP_RAW_IMU] <= 4);
    CHECK(count[FCP_MSP_STATUS] == 100);
    // Capped at 100 a second.
    fcpoll_init(&p, 250);
    CHECK(fcpoll_slots(&p) == 140);
}

// Armed, the sticks and the mode ranges are never asked for and their slots stay empty: the rest keep
// their counts and their spacing.
static void armed_table(void) {
    fcpoll_t p;
    int count[256], gap_max[256];
    fcpoll_init(&p, 0);
    int slots = run(&p, count, gap_max, 1);
    CHECK(slots == 10 * FCPOLL_SLOTS_PER_SEC);
    CHECK(count[FCP_MSP_RC] == 0 && count[FCP_MSP_MODE_RANGES] == 0 && count[0] == 100);
    CHECK(count[FCP_MSP_STATUS] == 140 && gap_max[FCP_MSP_STATUS] <= 6);
    CHECK(count[FCP_MSP_BATTERY_STATE] == 60);
    fcpoll_init(&p, FCPOLL_FC_IMU_HZ);
    run(&p, count, gap_max, 1);
    CHECK(count[FCP_MSP_RC] == 0 && count[FCP_MSP_MODE_RANGES] == 0 && count[0] == 100);
    CHECK(count[FCP_MSP_RAW_IMU] == 500 && gap_max[FCP_MSP_RAW_IMU] <= 2);
}

void test_fcpoll(void) {
    fc_imu_table();
    fcpoll_t p;
    fcpoll_init(&p, 0);
    CHECK(fcpoll_slots(&p) == FCPOLL_SLOTS_PER_SEC);
    int count[256] = { 0 }, last[256], gap_max[256] = { 0 };
    memset(last, -1, sizeof(last));
    // Ten seconds of slots.
    for (int slot = 0; slot < 10 * FCPOLL_SLOTS_PER_SEC; slot++) {
        uint8_t c = fcpoll_next(&p, 0);
        count[c]++;
        if (last[c] >= 0 && slot - last[c] > gap_max[c]) gap_max[c] = slot - last[c];
        last[c] = slot;
    }
    // Each as often as its row says, over ten seconds.
    CHECK(count[FCP_MSP_STATUS] == 140);
    CHECK(count[FCP_MSP_RC] == 90 && gap_max[FCP_MSP_RC] <= 14);   // 233 ms at most, over the mode ranges' slot
    CHECK(count[FCP_MSP_MODE_RANGES] == 10);
    CHECK(count[FCP_MSP_BATTERY_STATE] == 60 && count[FCP_MSP_ALTITUDE] == 60);
    CHECK(count[FCP_MSP_RAW_GPS] == 50 && count[FCP_MSP_COMP_GPS] == 50);
    CHECK(count[FCP_MSP_ANALOG] == 40 && count[FCP_MSP_BOXIDS] == 40);
    CHECK(count[FCP_MSP_FC_VERSION] == 30 && count[FCP_MSP_FC_VARIANT] == 30);
    CHECK(count[108] == 0);                         // attitude is not asked for
    CHECK(count[FCP_MSP_RAW_IMU] == 0);             // nor the FC's IMU: the camera has one
    // Spread: status (14 a second) is never more than 6 slots (100 ms) apart, battery (6, every 10 slots on average) not more than 13.
    CHECK(gap_max[FCP_MSP_STATUS] <= 6);
    CHECK(gap_max[FCP_MSP_BATTERY_STATE] <= 13);
    // Nothing else is ever asked.
    int total = 0;
    for (int i = 0; i < 256; i++) total += count[i];
    CHECK(total == 10 * FCPOLL_SLOTS_PER_SEC);
    CHECK(count[0] == 0);                           // disarmed, every slot asks something
    armed_table();
}
