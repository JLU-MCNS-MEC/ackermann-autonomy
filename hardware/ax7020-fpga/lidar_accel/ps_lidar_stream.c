// AX7020 PS+PL Live Streamer v2:
//   - Mid-360s UDP (56301) -> FPGA Hardware Accelerator (0x43C0_0000) -> @@F,...
//   - Orbbec Gemini RGB (/dev/video0 V4L2 MJPEG) -> @@J,<base64_jpg> every ~1.2s
//   - Non-blocking stdin control: "ROI,xmin,xmax,ymin,ymax,zmin,zmax\n" writes FPGA ROI regs live!

#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <unistd.h>
#include <fcntl.h>
#include <time.h>
#include <errno.h>
#include <sys/mman.h>
#include <sys/ioctl.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <arpa/inet.h>
#include <linux/videodev2.h>

#define ACCEL_BASE  0x43C00000UL
#define MAX_BG_PTS  120
#define MAX_ROI_PTS 200

#pragma pack(push, 1)
typedef struct { int32_t x, y, z; uint8_t r, t; } livox_pt_t;
typedef struct {
    uint8_t ver; uint16_t len, ti, dot_num, udp_cnt;
    uint8_t fc, dt, tt, rsvd[12]; uint32_t crc; uint64_t ts;
    livox_pt_t pts[96];
} livox_pkt_t;
typedef struct { int16_t x, y; } xy16_t;
#pragma pack(pop)

static uint64_t now_us(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000ULL + ts.tv_nsec / 1000ULL;
}

static inline int16_t c16(int32_t v) {
    return v > 32767 ? 32767 : (v < -32768 ? -32768 : (int16_t)v);
}

static const char b64t[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
static void print_b64(const uint8_t *in, size_t len) {
    for (size_t i = 0; i < len; i += 3) {
        uint32_t v = ((uint32_t)in[i] << 16)
                   | ((i + 1 < len) ? ((uint32_t)in[i + 1] << 8) : 0)
                   | ((i + 2 < len) ? (uint32_t)in[i + 2] : 0);
        putchar(b64t[(v >> 18) & 63]);
        putchar(b64t[(v >> 12) & 63]);
        putchar((i + 1 < len) ? b64t[(v >> 6) & 63] : '=');
        putchar((i + 2 < len) ? b64t[v & 63] : '=');
    }
}

typedef struct {
    int fd;
    void *bufs[2];
    size_t lens[2];
    int ok;
} cam_t;

static void cam_init(cam_t *c) {
    memset(c, 0, sizeof(*c));
    c->fd = open("/dev/video0", O_RDWR | O_NONBLOCK);
    if (c->fd < 0) return;
    struct v4l2_format fmt;
    memset(&fmt, 0, sizeof(fmt));
    fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    fmt.fmt.pix.width = 320;
    fmt.fmt.pix.height = 240;
    fmt.fmt.pix.pixelformat = V4L2_PIX_FMT_MJPEG;
    if (ioctl(c->fd, VIDIOC_S_FMT, &fmt) < 0) { close(c->fd); c->fd = -1; return; }
    struct v4l2_requestbuffers req;
    memset(&req, 0, sizeof(req));
    req.count = 2; req.type = V4L2_BUF_TYPE_VIDEO_CAPTURE; req.memory = V4L2_MEMORY_MMAP;
    if (ioctl(c->fd, VIDIOC_REQBUFS, &req) < 0) { close(c->fd); c->fd = -1; return; }
    for (int i = 0; i < 2; i++) {
        struct v4l2_buffer b;
        memset(&b, 0, sizeof(b));
        b.type = V4L2_BUF_TYPE_VIDEO_CAPTURE; b.memory = V4L2_MEMORY_MMAP; b.index = i;
        if (ioctl(c->fd, VIDIOC_QUERYBUF, &b) < 0) { close(c->fd); c->fd = -1; return; }
        c->lens[i] = b.length;
        c->bufs[i] = mmap(NULL, b.length, PROT_READ | PROT_WRITE, MAP_SHARED, c->fd, b.m.offset);
        ioctl(c->fd, VIDIOC_QBUF, &b);
    }
    int type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    if (ioctl(c->fd, VIDIOC_STREAMON, &type) < 0) { close(c->fd); c->fd = -1; return; }
    c->ok = 1;
}

static void cam_emit_if_ready(cam_t *c, uint32_t cam_seq) {
    if (!c->ok) return;
    struct v4l2_buffer b;
    int got = -1;
    uint32_t used = 0;
    // Drain to latest buffer
    for (int k = 0; k < 2; k++) {
        memset(&b, 0, sizeof(b));
        b.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        b.memory = V4L2_MEMORY_MMAP;
        if (ioctl(c->fd, VIDIOC_DQBUF, &b) < 0) break;
        if (got >= 0) {
            struct v4l2_buffer prev;
            memset(&prev, 0, sizeof(prev));
            prev.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
            prev.memory = V4L2_MEMORY_MMAP;
            prev.index = got;
            ioctl(c->fd, VIDIOC_QBUF, &prev);
        }
        got = b.index;
        used = b.bytesused;
    }
    if (got >= 0) {
        const uint8_t *p = (const uint8_t *)c->bufs[got];
        if (used > 100 && used <= 40000 && p[0] == 0xFF && p[1] == 0xD8) {
            printf("@@J,%u,", cam_seq);
            print_b64(p, used);
            putchar('\n');
            fflush(stdout);
        }
        struct v4l2_buffer q;
        memset(&q, 0, sizeof(q));
        q.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        q.memory = V4L2_MEMORY_MMAP;
        q.index = got;
        ioctl(c->fd, VIDIOC_QBUF, &q);
    }
}

int main(void) {
    int fd = open("/dev/mem", O_RDWR | O_SYNC);
    if (fd < 0) { perror("open /dev/mem"); return 1; }
    volatile uint32_t *reg = (volatile uint32_t *)mmap(
        NULL, 4096, PROT_READ | PROT_WRITE, MAP_SHARED, fd, ACCEL_BASE);
    if (reg == MAP_FAILED) { perror("mmap"); return 1; }
    if (reg[0] != 0x11DA3601U) { fprintf(stderr, "BAD MAGIC 0x%08x\n", reg[0]); return 1; }

    int16_t xmin = 150, xmax = 4000, ymin = -1000, ymax = 1000, zmin = -300, zmax = 1500;
    reg[2] = ((uint32_t)(uint16_t)xmax << 16) | (uint16_t)xmin;
    reg[3] = ((uint32_t)(uint16_t)ymax << 16) | (uint16_t)ymin;
    reg[4] = ((uint32_t)(uint16_t)zmax << 16) | (uint16_t)zmin;
    reg[1] = 2;

    // Keep stdin/stdout blocking (shared tty file!) and poll stdin with select()
    char cmdbuf[128];
    int cmdlen = 0;

    cam_t cam;
    cam_init(&cam);

    int sock = socket(AF_INET, SOCK_DGRAM, 0);
    int rbuf = 1024 * 1024;
    setsockopt(sock, SOL_SOCKET, SO_RCVBUF, &rbuf, sizeof(rbuf));
    struct sockaddr_in a;
    memset(&a, 0, sizeof(a));
    a.sin_family = AF_INET;
    a.sin_port = htons(56301);
    if (bind(sock, (struct sockaddr *)&a, sizeof(a)) < 0) { perror("bind"); return 1; }

    xy16_t bg[MAX_BG_PTS];
    xy16_t roi[MAX_ROI_PTS];
    livox_pkt_t pkt;

    uint64_t t0 = now_us();
    uint64_t t_cam = t0;
    uint32_t seq = 0, cam_seq = 0, bg_n = 0, roi_n = 0, bg_stride = 0, roi_stride = 0;

    while (1) {
        // Check stdin for ROI update commands using non-blocking select()
        for (;;) {
            fd_set rfds;
            struct timeval tv0 = {0, 0};
            FD_ZERO(&rfds);
            FD_SET(STDIN_FILENO, &rfds);
            if (select(STDIN_FILENO + 1, &rfds, NULL, NULL, &tv0) <= 0) break;
            char ch;
            if (read(STDIN_FILENO, &ch, 1) != 1) break;
            if (ch == '\n' || ch == '\r') {
                cmdbuf[cmdlen] = '\0';
                if (strcmp(cmdbuf, "QUIT") == 0) return 0;
                int a0, a1, a2, a3, a4, a5;
                if (sscanf(cmdbuf, "ROI,%d,%d,%d,%d,%d,%d", &a0, &a1, &a2, &a3, &a4, &a5) == 6) {
                    xmin = c16(a0); xmax = c16(a1);
                    ymin = c16(a2); ymax = c16(a3);
                    zmin = c16(a4); zmax = c16(a5);
                    reg[2] = ((uint32_t)(uint16_t)xmax << 16) | (uint16_t)xmin;
                    reg[3] = ((uint32_t)(uint16_t)ymax << 16) | (uint16_t)ymin;
                    reg[4] = ((uint32_t)(uint16_t)zmax << 16) | (uint16_t)zmin;
                    reg[1] = 2;
                }
                cmdlen = 0;
            } else if (cmdlen < (int)sizeof(cmdbuf) - 1) {
                cmdbuf[cmdlen++] = ch;
            }
        }

        ssize_t n = recv(sock, &pkt, sizeof(pkt), 0);
        if (n < 36 || pkt.dt != 1 || pkt.dot_num > 96) continue;

        for (int i = 0; i < pkt.dot_num; i++) {
            int16_t x = c16(pkt.pts[i].x);
            int16_t y = c16(pkt.pts[i].y);
            int16_t z = c16(pkt.pts[i].z);
            reg[5] = ((uint32_t)(uint16_t)y << 16) | (uint16_t)x;
            reg[6] = (uint16_t)z;

            if (x >= xmin && x <= xmax && y >= ymin && y <= ymax && z >= zmin && z <= zmax) {
                if ((roi_stride++ & 7) == 0 && roi_n < MAX_ROI_PTS) {
                    roi[roi_n].x = x; roi[roi_n].y = y; roi_n++;
                }
            } else {
                if ((bg_stride++ % 150) == 0 && bg_n < MAX_BG_PTS) {
                    bg[bg_n].x = x; bg[bg_n].y = y; bg_n++;
                }
            }
        }

        uint64_t now = now_us();
        if (now - t0 >= 100000ULL) {
            reg[1] = 1; // latch & clear FPGA accumulators
            uint32_t tot  = reg[7];
            uint32_t rcnt = reg[8];
            uint32_t dmin = reg[9] & 0xFFFF;
            uint32_t slr  = reg[10];
            uint32_t dl   = slr & 0xFFFF;
            uint32_t dr   = (slr >> 16) & 0xFFFF;
            uint32_t dc   = reg[11] & 0xFFFF;
            uint32_t leds = reg[12] & 0xF;

            printf("@@F,%u,%u,%u,%u,%u,%u,%u,%u,%d,%d,%d,%d,%d,%d,",
                   seq++, tot, rcnt, dmin, dl, dc, dr, leds,
                   (int)xmin, (int)xmax, (int)ymin, (int)ymax, (int)zmin, (int)zmax);
            print_b64((const uint8_t *)bg, bg_n * sizeof(xy16_t));
            putchar(',');
            print_b64((const uint8_t *)roi, roi_n * sizeof(xy16_t));
            putchar('\n');
            fflush(stdout);

            // Emit Gemini RGB JPEG at ~6-8 FPS (fits in 921600 baud)
            if (now - t_cam >= 110000ULL) {
                cam_emit_if_ready(&cam, ++cam_seq);
                t_cam = now_us();
            }
            // Start next 100ms LiDAR accumulation window AFTER UART TX finishes!
            t0 = now_us();
            bg_n = 0; roi_n = 0; bg_stride = 0; roi_stride = 0;
        }
    }
    return 0;
}
