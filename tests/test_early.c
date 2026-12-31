#include "backends/ar9311/early.h"
#include "check.h"

// How far the encoder ends behind the camera's last row (us; under 0: it read
// rows not yet written, a torn picture), from the row `at` it starts at: the
// rows left land one a `line_ps`-paced step, the picture takes 6.3 us a row of
// 1920 columns. The 0.9 ms the encoder adds to every picture is left out: when
// in the picture it falls is not known.
static int behind(uint32_t line_ps, int sensor_rows, int cap_h, int at, int first, int w, int h) {
    const double row_us = line_ps / 1e6 * sensor_rows / cap_h;
    return (int)(6.3 * w / 1920 * h - (first + h - 1 - at) * row_us);
}

#define LINE 14814815u       // the SC231AI's and the NT99235's: 2240 / 151.2 MHz
#define LINE_FAST 12962963u  // the SC231AI at 720p100

void test_early(void) {
    // The estimate against what the bench saw on a P1 Air at 1080p60: whole
    // from rows 704 and 768, torn from 576; a strip of 556 rows whole started
    // 200 rows early, torn at 300.
    CHECK(behind(LINE, 1080, 1080, 768, 0, 1920, 1080) > 2000);
    CHECK(behind(LINE, 1080, 1080, 704, 0, 1920, 1080) > 500);
    CHECK(behind(LINE, 1080, 1080, 576, 0, 1920, 1080) < 0);
    CHECK(behind(LINE, 1080, 1080, 355, 0, 1920, 556) > 500);
    CHECK(behind(LINE, 1080, 1080, 255, 0, 1920, 556) < 0);

    // 1080p60 and 1080p50 (the same lines, a longer frame): row 768, as before.
    CHECK(early_start_row(LINE, 1080, 1080, 0, 1920, 1080, 0) == 768);

    // 720p60 and 720p50, the 1080 rows scaled to 720: from row 512, the row it
    // had, the encoder is more than a millisecond ahead of the camera at the
    // end, the 0.9 ms not enough to make up for it. It starts late enough now.
    CHECK(behind(LINE, 1080, 720, 512, 0, 1280, 720) < -1000);
    const int r = early_start_row(LINE, 1080, 720, 0, 1280, 720, 0);
    CHECK(r == 682);
    CHECK(behind(LINE, 1080, 720, r, 0, 1280, 720) > 2000);

    // 720p90 and 720p100, the sensor's own 720 rows: as before.
    CHECK(early_start_row(LINE, 720, 720, 0, 1280, 720, 0) == 512);
    CHECK(early_start_row(LINE_FAST, 720, 720, 0, 1280, 720, 0) == 512);

    // 4:3, whole and scaled: the rows it had.
    CHECK(early_start_row(LINE, 1080, 1080, 12, 1408, 1056, 1) == 878);
    CHECK(early_start_row(LINE, 1080, 720, 0, 960, 720, 1) == 718);
    CHECK(early_start_row(LINE, 720, 720, 0, 960, 720, 1) == 717);
    CHECK(behind(LINE, 1080, 1080, 878, 12, 1408, 1056) > 1500);
    CHECK(behind(LINE, 1080, 720, 718, 0, 960, 720) > 2000);

    // A larger readout scaled to 1080 rows: never sooner than row 768.
    for (uint32_t line = 6000000; line < 20000000; line += 500000) {
        const int s = early_start_row(line, 1440, 1080, 0, 1920, 1080, 0);
        CHECK(s >= 768 && s < 1080);
        CHECK(behind(line, 1440, 1080, s, 0, 1920, 1080) > 1500);
    }
}
