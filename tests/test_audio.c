// The G.726LE encoder's framing: 512 samples (64 ms at 8 kHz) pack
// LSB-first into the 192 bytes of a stock fmt 3 packet, and a reset
// encoder is deterministic. The byte vector pins the packing order
// (MSB-first is the other G.726 variant and would differ).
#include "check.h"

#include <stdint.h>
#include <string.h>

#include "audio/g726_enc.h"
#include "audio/sei.h"

// The sound in the video (audio/sei.c): one SEI NAL unit with what was pushed
// since the last, in order, the encoder running on from block to block.
static unsigned sei_body(const uint8_t *nal, uint32_t n, uint8_t *body) {
    // 00 00 00 01, a suffix SEI's header, then the rbsp with no start code in it.
    CHECK(n > 6 && nal[0] == 0 && nal[1] == 0 && nal[2] == 0 && nal[3] == 1);
    CHECK(nal[4] == (40 << 1) && nal[5] == 1);
    uint8_t rb[1024];
    unsigned r = 0;
    int zeros = 0;
    for (uint32_t i = 6; i < n; i++) {
        if (zeros >= 2) CHECK(nal[i] == 3 || nal[i] > 3);   // never 00 00 0x
        if (zeros >= 2 && nal[i] == 3) { zeros = 0; continue; }
        rb[r++] = nal[i];
        zeros = nal[i] == 0 ? zeros + 1 : 0;
    }
    CHECK(rb[0] == 5);
    unsigned i = 1, size = 0;
    while (rb[i] == 255) { size += 255; i++; }
    size += rb[i++];
    CHECK(i + size + 1 == r && rb[r - 1] == 0x80);
    memcpy(body, rb + i, size);
    return size;
}
static uint32_t rd32(const uint8_t *p) { return p[0] | p[1] << 8 | p[2] << 16 | (uint32_t)p[3] << 24; }

static void test_audio_sei(void) {
    int16_t pcm[AUDIO_SEI_BLOCK * 3];
    for (unsigned i = 0; i < sizeof(pcm) / sizeof(pcm[0]); i++) pcm[i] = (int16_t)(((i * 53) % 1600 - 800) * 10);
    // What one encoder makes of the three blocks, end to end.
    uint8_t want[AUDIO_SEI_BLOCK * 3 * 3 / 8];
    {
        g726_enc_t e;
        g726_enc_reset(&e);
        unsigned acc = 0, n = 0;
        int bits = 0;
        for (unsigned i = 0; i < sizeof(pcm) / sizeof(pcm[0]); i++) {
            acc |= g726_encode_sample(&e, pcm[i]) << bits;
            bits += 3;
            while (bits >= 8) { want[n++] = (uint8_t)acc; acc >>= 8; bits -= 8; }
        }
        CHECK(n == sizeof(want));
    }
    uint8_t nal[2048], body[1024];
    audio_sei_reset();
    CHECK(audio_sei(nal, sizeof(nal), 1000000, 1) == 0);          // nothing captured: no message

    audio_sei_push(pcm, 995000);
    audio_sei_push(pcm + AUDIO_SEI_BLOCK, 1005000);
    uint32_t n = audio_sei(nal, sizeof(nal), 1000000, 7);
    unsigned size = sei_body(nal, n, body);
    CHECK(size == 39 + 60);
    CHECK(memcmp(body, "kestrel-air-AUD1", 16) == 0);
    CHECK(body[16] == 1 && body[17] == 0);
    CHECK(body[18] == 7 && body[19] == 0);
    CHECK(rd32(body + 20) == 1000000 && rd32(body + 24) == 0);
    CHECK(body[28] == 3);
    CHECK(rd32(body + 29) == 0);
    CHECK((int32_t)rd32(body + 33) == -5000);                     // its first sample, 5 ms before the picture
    CHECK(body[37] == 160 && body[38] == 0);
    CHECK(memcmp(body + 39, want, 60) == 0);
    CHECK(audio_sei(nal, sizeof(nal), 1016667, 8) == 0);          // taken once

    // The next block goes on where those ended: sample 160, the same encoder.
    audio_sei_push(pcm + 2 * AUDIO_SEI_BLOCK, 1015000);
    n = audio_sei(nal, sizeof(nal), 1016667, 8);
    size = sei_body(nal, n, body);
    CHECK(size == 39 + 30 && body[17] == 0);
    CHECK(rd32(body + 29) == 160 && body[37] == 80);
    CHECK(memcmp(body + 39, want + 60, 30) == 0);

    // No picture for a second: the newest 160 ms only, and the message says sound was lost.
    for (int i = 0; i < 100; i++) audio_sei_push(pcm, 2000000 + (uint64_t)i * 10000);
    n = audio_sei(nal, sizeof(nal), 3000000, 9);
    size = sei_body(nal, n, body);
    CHECK(size == 39 + 16 * 30 && body[17] == 1);
    CHECK(rd32(body + 29) == 240 + 84 * 80);
    CHECK((body[37] | body[38] << 8) == 16 * 80);
    CHECK((int32_t)rd32(body + 33) == 2000000 + 84 * 10000 - 3000000);

    // A message that does not fit is dropped, and the next one says so.
    audio_sei_push(pcm, 3010000);
    CHECK(audio_sei(nal, 40, 3016667, 10) == 0);
    audio_sei_push(pcm, 3020000);
    n = audio_sei(nal, sizeof(nal), 3033333, 11);
    size = sei_body(nal, n, body);
    CHECK(size == 39 + 30 && body[17] == 1);
    CHECK(rd32(body + 29) == 240 + 101 * 80);

    // A new capture starts again at sample 0, with nothing left over.
    audio_sei_push(pcm, 4000000);
    audio_sei_reset();
    CHECK(audio_sei(nal, sizeof(nal), 4000000, 12) == 0);
    audio_sei_push(pcm, 4010000);
    n = audio_sei(nal, sizeof(nal), 4016667, 13);
    size = sei_body(nal, n, body);
    CHECK(rd32(body + 29) == 0 && body[17] == 0);
    CHECK(memcmp(body + 39, want, 30) == 0);
}

void test_audio(void) {
    test_audio_sei();
    int16_t pcm[512];
    for (int i = 0; i < 512; i++) pcm[i] = (int16_t)(((i * 37) % 2000 - 1000) * 8);

    static const uint8_t want[16] = {
        0x24, 0x49, 0x92, 0x24, 0xc9, 0xda, 0xb6, 0x6d,
        0x18, 0x00, 0x10, 0x49, 0x92, 0x24, 0x49, 0x92,
    };
    g726_enc_t enc;
    uint8_t out[192], again[192];
    g726_enc_reset(&enc);
    CHECK(g726_encode_512(&enc, pcm, out) == 192);
    CHECK(memcmp(out, want, sizeof(want)) == 0);

    // A fresh session resets the state: same input, same bytes.
    g726_enc_reset(&enc);
    CHECK(g726_encode_512(&enc, pcm, again) == 192);
    CHECK(memcmp(out, again, sizeof(out)) == 0);

    // Silence encodes to zero codes.
    memset(pcm, 0, sizeof(pcm));
    g726_enc_reset(&enc);
    CHECK(g726_encode_512(&enc, pcm, out) == 192);
    for (unsigned i = 0; i < sizeof(out); i++) CHECK(out[i] == 0);
}
