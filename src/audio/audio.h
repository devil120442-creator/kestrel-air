// SPDX-License-Identifier: GPL-3.0-only
// Lite+ microphone audio to the ground (stock fmt 3, G.726LE 24 kbit/s).
#pragma once
// Ground cmd 0x2b (stock SG_MSG_ID_SET_AUDIO_SEND_EN): chn/en. Default off:
// nothing is captured or sent until the ground enables it, as stock does
// while recording with its audio switch on. Starts/stops the capture+send
// thread (audio.c). No-op on units without a microphone: the Lite (it has
// the camera IMU instead) and the AR9311 backend.
void audio_set_enabled(int chn, int en);
// Ours (KA_CMD_AUDIO): the same sound in the video, after each picture as SEI
// (audio/sei.h), for a kestrel-gnd - no later than the picture it goes with.
// on: what the ground said, 1 or 0; -1 when the link drops: off until a
// ground says so again.
void audio_set_video(int on);
// Its wind filter (KA_CMD_AUDIO bit 1, audio/wind.h): a high-pass before the
// sound is encoded, for the video and for the packets alike.
void audio_set_wind(int on);
// A unit whose camera has a microphone - the Lite+'s camera (the OS02K10),
// on any air unit - and whose image has the sound devices: its info says audio=1.
int audio_has_mic(void);
