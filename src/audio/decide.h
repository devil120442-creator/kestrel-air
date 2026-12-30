// SPDX-License-Identifier: GPL-3.0-only
// What the capture decides without its hardware, apart from audio.c so the
// PC tests can pin it (tests/test_audio.c).
#pragma once

#include <errno.h>

// Who wants the sound, and how: a stock ground its fmt 3 packets (cmd 0x2b),
// a kestrel-gnd the video's SEI (KA_CMD_AUDIO, audio/sei.c).
#define AUDIO_WANT_PACKETS 1
#define AUDIO_WANT_VIDEO   2

// How the capture runs for what is wanted: one way at a time. The video's
// sound goes before the packets: a ground that asked for both (a kestrel-gnd
// that sent stock's switch before it knew the air unit) uses the video's
// only, and each packet would be a write to the ground from the capture
// thread, which can wait 600 ms on a weak link with no microphone read
// meanwhile - gaps in the video's sound. The packets come back when the
// video's sound is no longer wanted and stock's switch still is.
static inline int audio_mode(int want)
{
    return (want & AUDIO_WANT_VIDEO) ? AUDIO_WANT_VIDEO : (want & AUDIO_WANT_PACKETS);
}

// AI_GET_FRAME gave no frame: none yet (ask again), or an error? r is what
// the ioctl returned, err the errno this call left (0 was put there before
// it). The driver hands its own codes back as r, and errno is then not
// written at all: it speaks of this call only beside r == -1. Read without
// that, an EAGAIN left by an earlier call (a write to the ground that timed
// out) made every failure "none yet", asked again at once.
#define AUDIO_AI_NO_FRAME ((int)0xa0158016)   // the driver's own "none yet"
static inline int audio_frame_again(int r, int err)
{
    return r == AUDIO_AI_NO_FRAME || (r == -1 && (err == ETIMEDOUT || err == EAGAIN));
}
