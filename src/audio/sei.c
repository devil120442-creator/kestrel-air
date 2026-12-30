// The microphone's sound as H.265 SEI after each picture (sei.h). No hardware
// here: audio.c captures and hands the blocks over, video.c asks for the
// message with each picture's last slice.
//
// One user_data_unregistered message (payloadType 5) in a suffix SEI NAL unit
// (type 40), its body:
//    0..15  "kestrel-air-AUD1"
//   16      1, the layout's version
//   17      flags: 1 = sound was lost before this message (the pictures
//           stopped for longer than is kept here, a message did not fit, or
//           it was too old for any picture)
//   18..19  u16 LE: the picture's number
//   20..27  u64 LE: the picture's capture time, us (KA_H_PTS)
//   28      the codec: 3 = G.726 at 24 kbit/s, 8 kHz mono, 3-bit codes packed
//           LSB-first - the payload of stock's fmt 3 audio packets
//   29..32  u32 LE: the number of its first sample, from 0 at the capture's
//           start; a ground sees lost sound as a jump in it
//   33..36  i32 LE: when that sample was captured, us after the picture
//           (negative: before it)
//   37..38  u16 LE: its samples, a multiple of AUDIO_SEI_BLOCK
//   39..    the codes, 3 bytes for every 8 samples
// The encoder runs on from block to block (it is reset with the capture), so
// a ground decodes the messages in order with one decoder.
//
// At 60 pictures a second a message holds 80 or 160 samples, 30 or 60 bytes
// of codes; with its 50-odd bytes of wrapping the sound takes some 50 kbit/s
// of the link, 70 at 120 pictures a second.
#include "audio/sei.h"
#include "audio/g726_enc.h"

#include <pthread.h>
#include <string.h>

#define BLOCK_BYTES (AUDIO_SEI_BLOCK * 3 / 8)
#define KEPT 64          // blocks kept for a picture to take: 640 ms
#define MSG_BLOCKS 16    // blocks a message takes: 160 ms, 480 bytes
#define STALE_US 1000000 // sound this much older than a picture is not sent with it

_Static_assert(AUDIO_SEI_BLOCK % 8 == 0, "a block is whole bytes of 3-bit codes");

typedef struct {
    uint32_t first;      // its first sample's number
    uint64_t t;          // and capture time
    uint8_t code[BLOCK_BYTES];
} block_t;

static pthread_mutex_t mtx = PTHREAD_MUTEX_INITIALIZER;
static block_t kept[KEPT];
static uint32_t produced, consumed;   // blocks, mtx held
static int lost;                      // sound was dropped since the last message, mtx held
static g726_enc_t enc;                // the capture thread's alone
static uint32_t samples;              // the next block's first sample, the capture thread's alone

static void put16le(uint8_t *p, unsigned v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static void put32le(uint8_t *p, uint32_t v) { for (int i = 0; i < 4; i++) p[i] = (uint8_t)(v >> (8 * i)); }
static void put64le(uint8_t *p, uint64_t v) { for (int i = 0; i < 8; i++) p[i] = (uint8_t)(v >> (8 * i)); }

void audio_sei_reset(void) {
    pthread_mutex_lock(&mtx);
    produced = consumed = 0;
    lost = 0;
    pthread_mutex_unlock(&mtx);
    g726_enc_reset(&enc);
    samples = 0;
    (void)g726_encode_512;   // (the packets' own, audio.c)
}

void audio_sei_push(const int16_t *pcm, uint64_t t_us) {
    block_t b;
    b.first = samples;
    b.t = t_us;
    unsigned acc = 0, n = 0;
    int bits = 0;
    for (int i = 0; i < AUDIO_SEI_BLOCK; i++) {
        acc |= g726_encode_sample(&enc, pcm[i]) << bits;
        bits += 3;
        while (bits >= 8) { b.code[n++] = (uint8_t)acc; acc >>= 8; bits -= 8; }
    }
    samples += AUDIO_SEI_BLOCK;
    pthread_mutex_lock(&mtx);
    if (produced - consumed >= KEPT) { consumed = produced - KEPT + 1; lost = 1; }   // no picture took them
    kept[produced % KEPT] = b;
    produced++;
    pthread_mutex_unlock(&mtx);
}

uint32_t audio_sei(uint8_t *dst, uint32_t room, uint64_t pts, uint16_t pic) {
    static block_t take[MSG_BLOCKS];   // the video thread's alone
    int n = 0, flags;
    pthread_mutex_lock(&mtx);
    // Sound older than a message holds is late by now: the newest only.
    if (produced - consumed > MSG_BLOCKS) { consumed = produced - MSG_BLOCKS; lost = 1; }
    while (consumed < produced) {
        const block_t *b = &kept[consumed++ % KEPT];
        // Sound a second older than the picture is no picture's. It is what
        // a capture left when it ended with the link: the next link's first
        // picture met it here, minutes old, and carried it to a ground that
        // had asked for none. (The last blocks before an ordinary "off" are
        // a few ms old at the next picture, and still go.)
        if (pts > b->t + STALE_US) { lost = 1; continue; }
        take[n++] = *b;
    }
    flags = lost;
    lost = 0;
    pthread_mutex_unlock(&mtx);
    if (!n) {
        if (flags) { pthread_mutex_lock(&mtx); lost = 1; pthread_mutex_unlock(&mtx); }
        return 0;
    }

    static uint8_t body[39 + MSG_BLOCKS * BLOCK_BYTES];
    memcpy(body, "kestrel-air-AUD1", 16);
    unsigned o = 16;
    body[o++] = 1;
    body[o++] = (uint8_t)flags;
    put16le(body + o, pic); o += 2;
    put64le(body + o, pts); o += 8;
    body[o++] = 3;
    put32le(body + o, take[0].first); o += 4;
    put32le(body + o, (uint32_t)(int32_t)((int64_t)take[0].t - (int64_t)pts)); o += 4;
    put16le(body + o, (unsigned)n * AUDIO_SEI_BLOCK); o += 2;
    for (int i = 0; i < n; i++) { memcpy(body + o, take[i].code, BLOCK_BYTES); o += BLOCK_BYTES; }

    // rbsp: payloadType 5, payloadSize, the body, rbsp_trailing_bits
    static uint8_t rbsp[sizeof(body) + 16];
    unsigned r = 0;
    rbsp[r++] = 5;
    for (unsigned sz = o; ; sz -= 255) {
        if (sz >= 255) rbsp[r++] = 255;
        else { rbsp[r++] = (uint8_t)sz; break; }
    }
    memcpy(rbsp + r, body, o);
    r += o;
    rbsp[r++] = 0x80;
    if (room < 6 + r + r / 2) {          // no room after this picture: that sound is lost
        pthread_mutex_lock(&mtx);
        lost = 1;
        pthread_mutex_unlock(&mtx);
        return 0;
    }
    uint32_t w = 0;
    dst[w++] = 0; dst[w++] = 0; dst[w++] = 0; dst[w++] = 1;
    dst[w++] = 40 << 1; dst[w++] = 1;            // suffix SEI, layer 0, temporal id 0
    int zeros = 0;
    for (unsigned i = 0; i < r; i++) {
        if (zeros >= 2 && rbsp[i] <= 3) { dst[w++] = 3; zeros = 0; }
        dst[w++] = rbsp[i];
        zeros = rbsp[i] == 0 ? zeros + 1 : 0;
    }
    return w;
}
