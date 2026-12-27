// Which air unit this is: the Ascent Lite, Lite+, Nexus X5 or GT Pro 4W (see model.c).
#pragma once

#define BOARD_TYPE_FILE "/usrdata/fpv/fpv_board_type"

int  model_init(const char *board_type_file);  // 0, or -1: a board kestrel-air does not run on
int  model_board_type(void);    // stock's board type: 482 (Lite), 472 (Lite+), 4722 (Nexus X5) or 4861 (GT Pro 4W)
int  model_prj(void);           // stock's project number for it: 4, 7, 10 or 5
int  model_lite_plus(void);     // the Lite+: its FEM to high power above 23 dBm
int  model_two_paths(void);     // the Lite+ and Nexus X5: four power offsets, FEM low at start
int  model_switches_path_b(void);  // the second RF path is switched with power: not on the Nexus X5
int  model_gt_pro(void);        // the GT Pro 4W: an external amplifier, its own power levels, a PS5280
int  model_max_dbm(void);       // the unit's top TX power: Lite 19, Lite+ and Nexus X5 26, GT Pro 34, P1 Air 23, Draco Air 28
int  model_cam_imu(void);       // an IMU on the camera head: the Lite yes, the others no
const char *model_name(void);
const char *model_bind_input(void); // evdev name of the pair button, AR9311 boards only
const char *model_led_path(int red); // sysfs brightness path of the status LED, AR9311 boards only

int model_radio_defaults(void); // Legacy power-offset files and empty peer defaults
