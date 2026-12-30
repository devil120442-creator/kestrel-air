// SPDX-License-Identifier: GPL-3.0-only
// The Lite+ camera's microphone: AI PCM capture -> software G.726LE 24 kbit/s
// encode -> stock fmt 3 packets on ground port 2 (com-msg type 6):
//   [0]=6 [1]=0x10 [2]=3 [3]=seq&0x3f [4..7]=pts_ms LE [8..199]=192 B
// 512 samples (64 ms) per packet, ~15.6 packets/s. This is what the stock
// Lite+ sends on the wire (1090/1090 packets fmt 3 in a stock capture);
// fmt 2 (AAC) exists in stock code but was never observed on the wire, so
// it is not sent here. Gated by ground cmd 0x2b, default off (audio.h).
//
// The shipped libss_mpi.so has no ss_mpi_ai_* symbols, so capture talks to
// the kernel directly: the ioctl numbers, struct layouts and call order
// below (including the aio_attr and acodec values, and the two read-and-
// discard calls SYS_GET_KERNEL_CFG / AI_GET_POOL_USER_CNT) mirror the stock
// air app ar_ldyhs_sky, reverse-engineered from it and verified on a Lite+
// (standalone capture 2026-12-15: intelligible 8 kHz PCM; then end to end
// into a ground DVR recording). No new driver work: the stock loader has
// already insmod'ed ot_aio/ai/ao/aenc/adec/acodec before kestrel-air
// starts, so /dev/ai, /dev/acodec, /dev/ab and /dev/sys exist at boot.
// The encoder is integer-only (g726_enc.h), so it adds no float-ABI need;
// the unit's binary must stay softfp (see README, How to Build).
#include "audio/audio.h"
#include "audio/decide.h"
#include "audio/sei.h"
#include "audio/wind.h"
#include "camera/pipeline.h"
#include "ground/ground.h"
#include "common/clock.h"

#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>

#ifdef KA_PLATFORM_AR9311
void audio_set_enabled(int chn, int en) { (void)chn; (void)en; }
void audio_set_video(int on) { (void)on; }
void audio_set_wind(int on) { (void)on; }
int audio_has_mic(void) { return 0; }
#else
#include "audio/g726_enc.h"

#define SYS_AUDIO_INIT     0x5924u
#define SYS_AUDIO_EXIT     0x5925u
#define SYS_GET_KERNEL_CFG 0x8008590eu
#define AB_INIT_POOL       0x7307u
#define AB_EXIT_POOL       0x7308u
#define AB_GET_POOL_INFO   0xc0287309u
#define AI_BIND_CHN        0x40045a00u
#define AI_SET_DEV_ATTR    0x40285a01u
#define AI_ENABLE_DEV      0x5a03u
#define AI_DISABLE_DEV     0x5a04u
#define AI_GET_POOL_ID     0x80045a05u
#define AI_GET_POOL_USER_CNT 0x80045a24u
#define AI_ENABLE_CHN      0x5a0cu
#define AI_DISABLE_CHN     0x5a0du
#define AI_GET_FRAME       0xc0785a08u
#define AI_RELEASE_FRAME   0x40705a09u
#define ACODEC_RESET       0x4100u
#define ACODEC_SET_FS      0xc0044101u
#define ACODEC_SET_MIXER   0xc0044102u
#define ACODEC_SET_IN_VOL  0xc0044103u

struct aio_attr {
    uint32_t sample_rate, bit_width, work_mode, sound_mode, expand_flag;
    uint32_t frame_num, point_num_per_frame, chn_cnt, clk_sel, i2s_type;
};
struct audio_frame {
    uint32_t bit_width, sound_mode;
    void *virt_addr[2];
    uint32_t phys_addr[2];
    uint64_t pts;
    uint32_t seq, len, pool_id[2];
};
struct ai_get_frame {
    struct audio_frame frm;
    uint8_t aec[0x40];
    int32_t milli_sec;
    uint32_t pad;
};
struct ai_release_frame {
    struct audio_frame frm;
    uint8_t aec[0x40];
};
_Static_assert(sizeof(struct aio_attr) == 0x28, "aio_attr");
_Static_assert(sizeof(struct audio_frame) == 0x30, "audio_frame");
_Static_assert(sizeof(struct ai_get_frame) == 0x78, "ai_get_frame");

// Who wants the sound, and how: a stock ground its fmt 3 packets (cmd 0x2b),
// a kestrel-gnd the video's SEI (KA_CMD_AUDIO, audio/sei.c). One capture,
// one way at a time: the video's sound before the packets (audio_mode,
// audio/decide.h).
#define WANT_PACKETS AUDIO_WANT_PACKETS
#define WANT_VIDEO   AUDIO_WANT_VIDEO
static volatile int want;
static volatile int wind_want;   // the wind filter (KA_CMD_AUDIO bit 1, audio/wind.h)
static pthread_t thread;
static int thread_running;
static pthread_mutex_t mtx = PTHREAD_MUTEX_INITIALIZER;

static void *mmz_mmap(uint32_t phys, uint32_t size, uint32_t *map_len)
{
    static int fd = -1;
    if (fd < 0) fd = open("/dev/mmz_userdev", 0x101002);
    if (fd < 0) return NULL;
    uint32_t off = phys & 0xfff, len = (size + off + 0xfff) & ~0xfffu;
    void *base = mmap(NULL, len, PROT_READ | PROT_WRITE, MAP_SHARED, fd, phys & ~0xfffu);
    if (base == MAP_FAILED) return NULL;
    *map_len = len;
    return (uint8_t *)base + off;
}

// One enable session: init AI like stock, capture/encode/send until the way
// it is wanted (audio_mode) changes, then tear down in stock order. Returns 0
// when that changed, -1 on an error.
//
// For the packets alone the microphone is read as stock reads it, 1024
// samples at a time. For the video that is 128 ms too slow - the sound would
// reach the ground that much after its picture - so it is read 10 ms at a
// time (80 samples, the least the AI device takes), or the next size up the
// device accepts.
static int audio_session(int mode)
{
    int rc = -1;
    int sysfd = open("/dev/sys", O_RDWR);
    int abfd = open("/dev/ab", O_RDWR);
    int aifd = open("/dev/ai", O_RDWR);
    if (sysfd < 0 || abfd < 0 || aifd < 0) {
        printf("audio: open sys/ab/ai failed errno=%d\n", errno);
        goto out_close;
    }
    ioctl(abfd, AB_INIT_POOL, NULL);
    ioctl(sysfd, SYS_AUDIO_INIT, NULL);
    uint32_t kcfg[2] = {0, 0};
    ioctl(sysfd, SYS_GET_KERNEL_CFG, kcfg);
    int gchn = 0;
    ioctl(aifd, AI_BIND_CHN, &gchn);
    struct aio_attr attr = {8000, 1, 0, 0, 0, 5, 1024, 1, 1, 0};
    if (mode & WANT_VIDEO) {
        static const uint32_t points[] = {80, 160, 320, 1024};
        int set = -1;
        for (unsigned i = 0; i < sizeof(points) / sizeof(points[0]) && set; i++) {
            attr.point_num_per_frame = points[i];
            attr.frame_num = points[i] < 1024 ? 10 : 5;
            set = ioctl(aifd, AI_SET_DEV_ATTR, &attr);
        }
        if (set) {
            printf("audio: set_dev_attr failed errno=%d\n", errno);
            goto out_exit;
        }
    } else if (ioctl(aifd, AI_SET_DEV_ATTR, &attr)) {
        printf("audio: set_dev_attr failed errno=%d\n", errno);
        goto out_exit;
    }
    ioctl(aifd, AI_ENABLE_DEV, NULL);
    int pool_id = -1;
    ioctl(aifd, AI_GET_POOL_ID, &pool_id);
    uint32_t pinfo[10] = {0};
    pinfo[0] = (uint32_t)pool_id;
    ioctl(abfd, AB_GET_POOL_INFO, pinfo);
    uint32_t pool_size = pinfo[6], pool_phys = pinfo[8], map_len = 0;
    void *pool_virt = mmz_mmap(pool_phys, pool_size, &map_len);
    if (!pool_virt) {
        printf("audio: pool mmap failed phys=0x%x size=%u\n", pool_phys, pool_size);
        goto out_disable;
    }
    int acfd = open("/dev/acodec", O_RDWR);
    if (acfd >= 0) {
        int v;
        ioctl(acfd, ACODEC_RESET, NULL);
        v = 1;  ioctl(acfd, ACODEC_SET_FS, &v);
        v = 2;  ioctl(acfd, ACODEC_SET_MIXER, &v);
        v = 30; ioctl(acfd, ACODEC_SET_IN_VOL, &v);
        close(acfd);
    }
    // Stock init disables AI, the enable path re-enables + enable_chn.
    ioctl(aifd, AI_DISABLE_DEV, NULL);
    ioctl(aifd, AI_ENABLE_DEV, NULL);
    ioctl(aifd, AI_ENABLE_CHN, NULL);
    printf("audio: capture on, %u samples at a time%s%s (pool phys=0x%x size=%u)\n",
           attr.point_num_per_frame, mode & WANT_PACKETS ? ", fmt 3 packets" : "",
           mode & WANT_VIDEO ? ", in the video" : "", pool_phys, pool_size);

    {
        g726_enc_t enc;
        g726_enc_reset(&enc);
        int16_t pcm[512];
        int have = 0;
        uint8_t seq = 0;
        uint64_t pkts = 0, samples_sent = 0;
        uint32_t pts0_ms = mono_ms32();
        int16_t blk[AUDIO_SEI_BLOCK];      // for the video: 10 ms blocks, whatever the read's size
        int blk_have = 0;
        uint64_t blk_t = 0, blocks = 0;
        struct wind_filter wind;           // before either encoder, while a ground wants it
        int wind_on = 0, wind_lo = 0, wind_hi = 0;
        uint32_t wind_said = 0;
        audio_sei_reset();
        rc = 0;
        while (audio_mode(want) == mode) {
            struct ai_get_frame g;
            memset(&g, 0, sizeof(g));
            g.milli_sec = 200;
            errno = 0;                         // this call's own, not what an earlier one left
            const uint64_t t_ask = mono_us();
            int r = ioctl(aifd, AI_GET_FRAME, &g);
            if (r != 0) {
                if (audio_frame_again(r, errno)) {
                    // None yet, which the driver says after waiting its 200 ms.
                    // Said at once, the wait is here: never a tight loop
                    // beside the encoder, whatever the driver does.
                    if (mono_us() - t_ask < 5000) usleep(10000);
                    continue;
                }
                printf("audio: get_frame -> %d errno=%d, stopping\n", r, errno);
                rc = -1;
                break;
            }
            struct audio_frame *f = &g.frm;
            uint32_t len = f->len;
            if (f->phys_addr[0] >= pool_phys &&
                f->phys_addr[0] + len <= pool_phys + pool_size && len <= 65536) {
                const int16_t *src = (const int16_t *)((uint8_t *)pool_virt +
                                                       (f->phys_addr[0] - pool_phys));
                uint32_t nsamp = len / 2;
                // The read returns with its last sample just captured: each
                // sample's own time counts back from now, 125 us apiece.
                const uint64_t t_end = mono_us();
                if (wind_want != wind_on) {
                    wind_on = wind_want;
                    wind_reset(&wind);
                    wind_lo = wind_hi = WIND_MIN_HZ;
                    wind_said = 0;
                    printf("audio: wind filter %s\n", wind_on ? "on" : "off");
                }
                for (uint32_t at = 0, n; at < nsamp; at += n) {
                int16_t cut[256];                  // a copy: the pool's is the driver's
                n = nsamp - at < 256 ? nsamp - at : 256;
                memcpy(cut, src + at, n * sizeof(cut[0]));
                if (wind_on) {
                    wind_run(&wind, cut, (int)n);
                    const int hz = wind_hz(&wind);
                    if (hz < wind_lo) wind_lo = hz;
                    if (hz > wind_hi) wind_hi = hz;
                    if ((wind_said += n) >= 10 * WIND_RATE) {   // where it was, each 10 s
                        printf("audio: wind filter at %d Hz (%d to %d in 10 s)\n", hz, wind_lo, wind_hi);
                        wind_lo = wind_hi = hz;
                        wind_said = 0;
                    }
                }
                for (uint32_t i = 0; i < n && (mode & WANT_VIDEO); i++) {
                    if (!blk_have) blk_t = t_end - (uint64_t)(nsamp - at - i) * 125;
                    blk[blk_have++] = cut[i];
                    if (blk_have == AUDIO_SEI_BLOCK) {
                        audio_sei_push(blk, blk_t);
                        blk_have = 0;
                        if (++blocks == 1 || blocks % 3000 == 0)
                            printf("audio: %llu blocks to the video\n", (unsigned long long)blocks);
                    }
                }
                for (uint32_t i = 0; i < n && (mode & WANT_PACKETS); i++) {
                    pcm[have++] = cut[i];
                    if (have == 512) {
                        uint8_t pkt[8 + 192];
                        pkt[0] = 6; pkt[1] = 0x10; pkt[2] = 3;
                        pkt[3] = seq++ & 0x3f;
                        uint32_t pts_ms = pts0_ms + (uint32_t)(samples_sent / 8);
                        memcpy(pkt + 4, &pts_ms, 4);
                        g726_encode_512(&enc, pcm, pkt + 8);
                        ground_send(pkt, sizeof(pkt));
                        samples_sent += 512;
                        if (++pkts == 1 || pkts % 200 == 0)
                            printf("audio: sent %llu fmt3 packets\n",
                                   (unsigned long long)pkts);
                        have = 0;
                    }
                }
                }
            }
            struct ai_release_frame rel;
            memset(&rel, 0, sizeof(rel));
            rel.frm = *f;
            ioctl(aifd, AI_RELEASE_FRAME, &rel);
        }
        printf("audio: capture off (%llu packets, %llu blocks to the video)\n",
               (unsigned long long)pkts, (unsigned long long)blocks);
    }

    ioctl(aifd, AI_DISABLE_CHN, NULL);
    uint32_t user_cnt = 0;
    ioctl(aifd, AI_GET_POOL_USER_CNT, &user_cnt);
    ioctl(aifd, AI_DISABLE_DEV, NULL);
    munmap((uint8_t *)pool_virt - (pool_phys & 0xfff), map_len);
    goto out_exit;
out_disable:
    ioctl(aifd, AI_DISABLE_DEV, NULL);
out_exit:
    ioctl(abfd, AB_EXIT_POOL, NULL);
    ioctl(sysfd, SYS_AUDIO_EXIT, NULL);
out_close:
    if (aifd >= 0) close(aifd);
    if (abfd >= 0) close(abfd);
    if (sysfd >= 0) close(sysfd);
    return rc;
}

static void *audio_thread(void *arg)
{
    (void)arg;
    for (;;) {
        const int mode = audio_mode(want);
        // Still wanted after an error: again in a second. What is wanted
        // changed: again at once, the new way.
        if (mode && audio_session(mode) && want) sleep(1);
        pthread_mutex_lock(&mtx);
        if (!want) {                       // looked at with the lock held: a
            thread_running = 0;            // word that came just now starts a
            pthread_mutex_unlock(&mtx);    // new thread, or finds this one
            return NULL;
        }
        pthread_mutex_unlock(&mtx);
    }
}

static void set_want(int bit, int on)
{
    pthread_mutex_lock(&mtx);
    want = on ? want | bit : want & ~bit;
    if (want && !thread_running) {
        // No thread (no memory for its stack): not marked as running, so the
        // next word from a ground tries again. (Set after the thread is
        // made: it touches thread_running only with this lock, held here.)
        const int e = pthread_create(&thread, NULL, audio_thread, NULL);
        if (e == 0) {
            thread_running = 1;
            pthread_detach(thread);
        } else {
            printf("audio: no capture thread (pthread_create: %d)\n", e);
        }
    }
    pthread_mutex_unlock(&mtx);
}

// The microphone comes with the camera, not with the board: the Lite+'s
// camera head (the OS02K10) carries one where the Lite's has its IMU, on
// whichever air unit it is fitted. The board's part is the sound devices the
// capture opens, which its image loads or does not.
int audio_has_mic(void)
{
    static int said = -1;
    const int camera = !strcmp(camera_sensor_name(), "os02k10");
    const int mic = camera && access("/dev/ai", F_OK) == 0 && access("/dev/acodec", F_OK) == 0;
    if (mic != said) {
        said = mic;
        printf("audio: the %s camera %s\n", camera_sensor_name(),
               mic ? "has a microphone: its sound is offered"
                   : camera ? "has a microphone, but this unit has no sound devices (/dev/ai, /dev/acodec)"
                            : "has no microphone");
    }
    return mic;
}

void audio_set_enabled(int chn, int en)
{
    printf("ground: audio chn %d on %d\n", chn, en);
    if (!audio_has_mic()) return;
    set_want(WANT_PACKETS, en != 0);
}

void audio_set_video(int on)
{
    if (!audio_has_mic()) return;
    if (on >= 0) printf("ground: audio in the video %d\n", on);
    set_want(WANT_VIDEO, on > 0);
}

void audio_set_wind(int on) { wind_want = on != 0; }
#endif
