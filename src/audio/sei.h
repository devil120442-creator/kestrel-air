// The microphone's sound in the video (KA_CMD_AUDIO): what was captured since
// the last picture rides after that picture as a suffix SEI, as the IMU's
// samples and the flight controller's answers do. The sound then arrives with
// the picture taken at the same moment: nothing to line up on the ground, and
// no more delay than the video's own. See sei.c for the message.
#pragma once

#include <stdint.h>

#define AUDIO_SEI_BLOCK 80   // samples a block: 10 ms at 8 kHz, 30 bytes of codes

// A new capture session: nothing kept, sample 0 next, the encoder reset.
void audio_sei_reset(void);
// One block of AUDIO_SEI_BLOCK samples (8 kHz, 16 bit, mono) whose first sample
// was captured at t_us (CLOCK_MONOTONIC, the clock of the pictures' capture
// stamps). From the capture thread.
void audio_sei_push(const int16_t *pcm, uint64_t t_us);
// The blocks that came since the last call, as one SEI NAL unit to go after
// the last slice of picture `pic` (captured at `pts`), after every other SEI.
// Blocks captured more than a second before the picture are dropped, not
// sent. Returns the bytes written, 0 for none. From the video thread.
uint32_t audio_sei(uint8_t *dst, uint32_t room, uint64_t pts, uint16_t pic);
