// The camera row at which a whole picture goes to the encoder while the rows
// under it are still landing (KA_EARLY_ROW, encoder.c). No V4L2 in here: it is
// tested on a PC (tests/test_early.c).
#pragma once
#include <stdint.h>

// `line_ps` and `sensor_rows`: the sensor's mode. `cap_h`: the rows the capture
// node delivers in that same readout, `crop_y` the first one coded, `w` x `h`
// the picture coded.
//
// Row 768 of 1080, as far down at another height, is right where the encoder
// takes longer over the rows left than the camera does: 1080p60. It does not
// where the picture is narrower or its rows land more slowly:
//  - 4:3 is fewer columns for the same rows;
//  - a scaled picture (720p60 and 720p50, from the 1080p readout) has all of
//    both: 1280 columns, and 720 rows in the time of 1080, 22.2 us each. From
//    row 512 the last one lands 4.6 ms later, and the encoder is through the
//    picture in 3.0 to 3.9: it read the bottom before the camera wrote it, and
//    the bottom of the picture before showed there (a tear).
// Those start later, to end 2.2 ms behind the camera's last row, as 1080p60
// does (6.3 us a row of 1920, in proportion to the columns). Never sooner than
// the plain fraction where the picture is scaled.
static inline int early_start_row(uint32_t line_ps, uint32_t sensor_rows, int cap_h, int crop_y,
                                  int w, int h, int is_4x3) {
    const int plain = cap_h * 64 / 90;
    const int is_scaled = sensor_rows != (uint32_t)cap_h;
    if (cap_h <= 0 || (!is_4x3 && !is_scaled)) return plain;
    const int row_us = (int)((uint64_t)line_ps * sensor_rows / (unsigned)cap_h / 1000000);
    const int spare = 63 * w / 1920 * h / 10 - 2200;
    const int row = crop_y + h - 1 - (spare > 0 && row_us > 0 ? spare / row_us : 0);
    return is_4x3 || row > plain ? row : plain;
}
