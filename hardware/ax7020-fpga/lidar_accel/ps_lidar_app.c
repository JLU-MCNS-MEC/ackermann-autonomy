// AX7020 PS Linux App: Livox Mid-360s UDP Point Cloud -> FPGA AXI3 Hardware Accelerator
// Receives live 1380-byte Livox Mid-360 Cartesian packets on UDP port 56301,
// streams points into PL hardware ROI/3-sector min-distance engine at 0x43C0_0000,
// cross-checks against pure ARM reference, and drives the 4 PL LEDs in real time.

#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <unistd.h>
#include <fcntl.h>
#include <time.h>
#include <sys/mman.h>
#include <sys/socket.h>
#include <arpa/inet.h>

#define ACCEL_BASE      0x43C00000UL
#define ACCEL_MAP_SIZE  0x1000UL

#define REG_MAGIC       (0x00 / 4)
#define REG_CMD         (0x04 / 4)
#define REG_ROI_X       (0x08 / 4)
#define REG_ROI_Y       (0x0C / 4)
#define REG_ROI_Z       (0x10 / 4)
#define REG_PT_XY       (0x14 / 4)
#define REG_PT_Z_GO     (0x18 / 4)
#define REG_LAT_TOTAL   (0x1C / 4)
#define REG_LAT_ROI     (0x20 / 4)
#define REG_LAT_MIN     (0x24 / 4)
#define REG_LAT_SECT_LR (0x28 / 4)
#define REG_LAT_SECT_C  (0x2C / 4)
#define REG_LED_STATUS  (0x30 / 4)
#define REG_PL_CYCLES   (0x34 / 4)

#pragma pack(push, 1)
typedef struct {
    int32_t x;
    int32_t y;
    int32_t z;
    uint8_t refl;
    uint8_t tag;
} livox_pt_t;

typedef struct {
    uint8_t  version;
    uint16_t length;
    uint16_t time_interval;
    uint16_t dot_num;
    uint16_t udp_cnt;
    uint8_t  frame_cnt;
    uint8_t  data_type;
    uint8_t  time_type;
    uint8_t  rsvd[12];
    uint32_t crc32;
    uint64_t timestamp;
    livox_pt_t pts[96];
} livox_pkt_t;
#pragma pack(pop)

static uint64_t now_us(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000ULL + (uint64_t)ts.tv_nsec / 1000ULL;
}

static inline int16_t clamp16(int32_t v) {
    if (v > 32767) return 32767;
    if (v < -32768) return -32768;
    return (int16_t)v;
}

static const char *fmt_mm(uint16_t mm, char *buf) {
    if (mm == 0xFFFF) return "  --- ";
    sprintf(buf, "%4umm", mm);
    return buf;
}

int main(int argc, char **argv) {
    int max_frames = (argc > 1) ? atoi(argv[1]) : 10; // 0 = run forever

    int fd = open("/dev/mem", O_RDWR | O_SYNC);
    if (fd < 0) { perror("open /dev/mem"); return 1; }
    volatile uint32_t *reg = (volatile uint32_t *)mmap(
        NULL, ACCEL_MAP_SIZE, PROT_READ | PROT_WRITE, MAP_SHARED, fd, ACCEL_BASE);
    if (reg == MAP_FAILED) { perror("mmap"); close(fd); return 1; }

    uint32_t magic = reg[REG_MAGIC];
    printf("FPGA Accelerator MAGIC = 0x%08x ", magic);
    if (magic != 0x11DA3601U) {
        printf("(MISMATCH! Expected 0x11DA3601)\n");
        return 1;
    }
    printf("(OK)\n");

    // Configure ROI: X=[150, 4000]mm, Y=[-1000, 1000]mm, Z=[-300, 1500]mm
    int16_t xmin = 150, xmax = 4000, ymin = -1000, ymax = 1000, zmin = -300, zmax = 1500;
    reg[REG_ROI_X] = ((uint32_t)(uint16_t)xmax << 16) | (uint16_t)xmin;
    reg[REG_ROI_Y] = ((uint32_t)(uint16_t)ymax << 16) | (uint16_t)ymin;
    reg[REG_ROI_Z] = ((uint32_t)(uint16_t)zmax << 16) | (uint16_t)zmin;
    reg[REG_CMD] = 0x2; // reset accumulators

    int sock = socket(AF_INET, SOCK_DGRAM, 0);
    if (sock < 0) { perror("socket"); return 1; }
    int rcvbuf = 1024 * 1024;
    setsockopt(sock, SOL_SOCKET, SO_RCVBUF, &rcvbuf, sizeof(rcvbuf));
    struct timeval tv = { .tv_sec = 2, .tv_usec = 0 };
    setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

    struct sockaddr_in addr;
    memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    addr.sin_port = htons(56301);
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
    if (bind(sock, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
        perror("bind UDP 56301");
        return 1;
    }

    printf("Listening on UDP 56301 (Livox Mid-360s) | ROI X[%d..%d] Y[%d..%d] Z[%d..%d] mm\n",
           xmin, xmax, ymin, ymax, zmin, zmax);
    printf("FRM | TOTAL |  ROI  |  MIN   |  LEFT  | CENTER | RIGHT  | LEDS | HW_US | SW_US | MATCH\n");

    livox_pkt_t pkt;
    int frame_id = 0;
    uint64_t frame_t0 = now_us();
    uint64_t hw_us_acc = 0, sw_us_acc = 0;
    uint32_t sw_roi = 0;
    uint16_t sw_min = 0xFFFF;

    while (max_frames == 0 || frame_id < max_frames) {
        ssize_t n = recv(sock, &pkt, sizeof(pkt), 0);
        if (n < 36) {
            printf("UDP timeout / short packet (n=%zd)\n", n);
            break;
        }
        if (pkt.data_type != 1 || pkt.dot_num > 96) continue;

        int cnt = pkt.dot_num;
        // 1. Feed FPGA accelerator (2 AXI writes per point)
        uint64_t t1 = now_us();
        for (int i = 0; i < cnt; i++) {
            int16_t x = clamp16(pkt.pts[i].x);
            int16_t y = clamp16(pkt.pts[i].y);
            int16_t z = clamp16(pkt.pts[i].z);
            reg[REG_PT_XY]   = ((uint32_t)(uint16_t)y << 16) | (uint16_t)x;
            reg[REG_PT_Z_GO] = (uint16_t)z;
        }
        uint64_t t2 = now_us();
        hw_us_acc += (t2 - t1);

        // 2. Pure ARM software reference on the exact same packet
        for (int i = 0; i < cnt; i++) {
            int16_t x = clamp16(pkt.pts[i].x);
            int16_t y = clamp16(pkt.pts[i].y);
            int16_t z = clamp16(pkt.pts[i].z);
            if (x >= xmin && x <= xmax && y >= ymin && y <= ymax && z >= zmin && z <= zmax) {
                sw_roi++;
                uint16_t ax = (x < 0) ? (uint16_t)(-x) : (uint16_t)x;
                uint16_t ay = (y < 0) ? (uint16_t)(-y) : (uint16_t)y;
                uint16_t mx = (ax >= ay) ? ax : ay;
                uint16_t mn = (ax >= ay) ? ay : ax;
                uint32_t d = (uint32_t)mx + (mn >> 1);
                if (d > 0xFFFF) d = 0xFFFF;
                if ((uint16_t)d < sw_min) sw_min = (uint16_t)d;
            }
        }
        uint64_t t3 = now_us();
        sw_us_acc += (t3 - t2);

        // Latch every 100ms (10 Hz LiDAR frame)
        if (t3 - frame_t0 >= 100000ULL) {
            reg[REG_CMD] = 0x1; // latch & clear
            uint32_t total = reg[REG_LAT_TOTAL];
            uint32_t roi   = reg[REG_LAT_ROI];
            uint16_t dmin  = (uint16_t)reg[REG_LAT_MIN];
            uint32_t slr   = reg[REG_LAT_SECT_LR];
            uint16_t dleft = (uint16_t)(slr & 0xFFFF);
            uint16_t dright= (uint16_t)(slr >> 16);
            uint16_t dcent = (uint16_t)reg[REG_LAT_SECT_C];
            uint32_t leds  = reg[REG_LED_STATUS] & 0xF;

            char bmin[16], bl[16], bc[16], br[16];
            char lstr[5] = {
                (leds & 1) ? '#' : '.',
                (leds & 2) ? '#' : '.',
                (leds & 4) ? '#' : '.',
                (leds & 8) ? '#' : '.',
                '\0'
            };
            int ok = (roi == sw_roi && dmin == sw_min);
            printf("%3d | %5u | %5u | %s | %s | %s | %s | %s | %5llu | %5llu | %s\n",
                   frame_id, total, roi,
                   fmt_mm(dmin, bmin), fmt_mm(dleft, bl), fmt_mm(dcent, bc), fmt_mm(dright, br),
                   lstr, (unsigned long long)hw_us_acc, (unsigned long long)sw_us_acc,
                   ok ? "EXACT" : "DIFF");
            fflush(stdout);

            frame_id++;
            frame_t0 = now_us();
            hw_us_acc = 0; sw_us_acc = 0;
            sw_roi = 0; sw_min = 0xFFFF;
        }
    }

    close(sock);
    munmap((void *)reg, ACCEL_MAP_SIZE);
    close(fd);
    return 0;
}
