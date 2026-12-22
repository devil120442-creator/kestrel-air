// What the air unit asks the flight controller (Betaflight, MSP) for, and when.
#pragma once
#include <stdint.h>

// MSP commands polled. The ground decodes the responses (kestrel-gnd).
enum {
    FCP_MSP_FC_VARIANT = 2, FCP_MSP_FC_VERSION = 3,
    FCP_MSP_MODE_RANGES = 34,       // whether arming is on a switch: the sticks work the ground's menu only then
    FCP_MSP_STATUS = 101,           // armed, flight mode flags
    FCP_MSP_RC = 105,               // the sticks and switches: the ground's menu, disarmed only
    FCP_MSP_RAW_IMU = 102,          // the FC's accelerometer and gyro: the HUD's motion without a camera IMU
    FCP_MSP_RAW_GPS = 106, FCP_MSP_COMP_GPS = 107,
    FCP_MSP_ATTITUDE = 108,         // roll, pitch, heading: the AR gates' level and north
    FCP_MSP_ALTITUDE = 109,
    FCP_MSP_ANALOG = 110,           // RSSI
    FCP_MSP_BOXIDS = 119,           // which modes the mode flags are, bit by bit
    FCP_MSP_BATTERY_STATE = 130,    // cells, voltage, current, mAh drawn
};

// Requests go one per slot, spread evenly: no request waits for a burst of the others.
// Each is asked for as often as its row in fcpoll.c says, and a second has as many
// slots as the rows ask for: 60 with the camera's IMU (one every 16.7 ms); with the
// flight controller's, its rate plus 40 (90 at 50 a second, one every 11.1 ms).
// MSP_RC's slots carry MSP_MODE_RANGES once a second, and go unused while the aircraft
// is armed (fcpoll_next).
#define FCPOLL_SLOTS_PER_SEC 60     // the camera IMU table's
#define FCPOLL_SLOTS_PER_SEC_AR 109 // the same while a ground races the AR gates, without the flight controller's IMU
#define FCPOLL_FC_IMU_HZ     50     // the flight controller's IMU, by default (--fc-imu-hz)
#define FCPOLL_FC_IMU_HZ_AR  75     // at least this often while a ground races the AR gates: they turn by it
#define FCPOLL_FC_ACC_HZ     50     // with the camera's IMU, the flight controller's as well (--fc-acc-hz):
                                    // its accelerometer, Betaflight's filtered, for the AR gates

typedef struct { uint8_t cmd, per_sec; } fcpoll_row_t;
typedef struct { int credit[16]; fcpoll_row_t rows[16]; int n, slots; unsigned rc_slots; } fcpoll_t;

// fc_imu_hz: the IMU data comes from the flight controller (a unit with no IMU on its
// camera, the Lite+ and the P1): its IMU is asked for this many times a second (1-100).
// 0: the camera has one; the flight controller's is then asked for fc_acc_hz times a
// second as well (0-100; 0: not at all), but only for the AR gates.
// ar: a ground races the AR gates (KA_CMD_AR): attitude, height and GPS asked for often.
void    fcpoll_init(fcpoll_t *p, int fc_imu_hz, int fc_acc_hz, int ar);
// The MSP command for this slot, or 0: nothing is asked. Armed, the sticks and the
// mode ranges are not asked for - the sticks fly the aircraft, and the ground's menu
// takes them only on the ground - and their slots stay empty, so the others keep
// their times.
uint8_t fcpoll_next(fcpoll_t *p, int armed);
int     fcpoll_slots(const fcpoll_t *p);    // slots a second
int     fcpoll_slot_us(const fcpoll_t *p);  // the time between two
