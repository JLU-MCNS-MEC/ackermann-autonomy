// AX7020 Hardware PWM (PL 0x43C0_0038/3C) + PS7 CAN0 EMIO (0xE000_8000) Control & Self-Test Utility
// Usage:
//   ./can_pwm_test pwm <freq_hz> <duty_pct>   (e.g. ./can_pwm_test pwm 50 7.5  for 1.5ms servo neutral)
//   ./can_pwm_test can_loopback               (runs PS7 CAN0 hardware internal loopback self-test)
//   ./can_pwm_test can_tx <id_hex> <b0> <b1>  (initializes CAN0 @ 500kbps Normal mode and sends a frame on J11 Pin3/4)

#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <unistd.h>
#include <fcntl.h>
#include <sys/mman.h>

#define PL_BASE    0x43C00000UL
#define SLCR_BASE  0xF8000000UL
#define CAN0_BASE  0xE0008000UL

static volatile uint32_t *map_phys(int fd, uint32_t addr) {
    void *p = mmap(NULL, 4096, PROT_READ | PROT_WRITE, MAP_SHARED, fd, addr);
    if (p == MAP_FAILED) { perror("mmap"); exit(1); }
    return (volatile uint32_t *)p;
}

static void can0_enable_clocks(volatile uint32_t *slcr) {
    slcr[0x008 / 4] = 0xDF0D; // SLCR_UNLOCK
    // Enable CAN0 AMBA peripheral clock (APER_CLK_CTRL bit 19)
    slcr[0x12C / 4] |= (1U << 19);
    // CAN_CLK_CTRL (0x11C): IO_PLL (1000MHz) / div0=10 / div1=5 => 20 MHz CAN_REF_CLK, enable CAN0 (bit 0)
    slcr[0x11C / 4] = (5U << 16) | (10U << 8) | (1U << 0);
    // CAN_MIOCLK_CTRL (0x120): use internal CAN0_REF_CLK (bit 6 = 0)
    slcr[0x120 / 4] &= ~(1U << 6);
    // Pulse CAN0_RST_CTRL (0x220 bit 0)
    slcr[0x220 / 4] |= 1U;
    usleep(100);
    slcr[0x220 / 4] &= ~1U;
    usleep(100);
}

static int can0_init(volatile uint32_t *can, int loopback) {
    // 1. Software Reset (SRR bit 0)
    can[0x00 / 4] = 0x1;
    usleep(1000);
    // Wait until in Configuration Mode (SR bit 0 = CONFIG)
    if (!(can[0x18 / 4] & 0x1)) {
        printf("CAN0 failed to enter CONFIG mode (SR=0x%08x)\n", can[0x18 / 4]);
        return -1;
    }
    // 2. Bit timing for 500 kbps @ 20 MHz CAN_REF_CLK:
    //    BRPR = 1 => TQ = (1+1)/20MHz = 100ns (20 TQ/bit)
    //    BTR  = SJW=1 (bits 8:7 = 0), TS2=4 (bits 6:4 = 3), TS1=15 (bits 3:0 = 14) => 1+15+4 = 20 TQ => 500 kbps
    can[0x08 / 4] = 1U;                        // BRPR
    can[0x0C / 4] = (0U << 7) | (3U << 4) | 14U; // BTR
    // 3. Mode Select Register (MSR 0x04): bit 1 = LBACK (1=loopback, 0=normal)
    can[0x04 / 4] = loopback ? 0x2U : 0x0U;
    // 4. Enable CAN0 (SRR bit 1 = CEN)
    can[0x00 / 4] = 0x2U;
    usleep(1000);
    return 0;
}

int main(int argc, char **argv) {
    if (argc < 2) {
        printf("Usage:\n  %s pwm <freq_hz> <duty_pct>\n  %s can_loopback\n  %s can_tx <id_hex> <b0_hex> <b1_hex>\n",
               argv[0], argv[0], argv[0]);
        return 1;
    }
    int fd = open("/dev/mem", O_RDWR | O_SYNC);
    if (fd < 0) { perror("open /dev/mem"); return 1; }

    if (strcmp(argv[1], "pwm") == 0 && argc >= 4) {
        volatile uint32_t *pl = map_phys(fd, PL_BASE);
        double freq = atof(argv[2]);
        double duty = atof(argv[3]);
        if (freq <= 0) freq = 50.0;
        if (duty < 0) duty = 0.0;
        if (duty > 100.0) duty = 100.0;
        uint32_t period = (uint32_t)(100000000.0 / freq);
        uint32_t high   = (uint32_t)(period * (duty / 100.0));
        pl[0x38 / 4] = period;
        pl[0x3C / 4] = high;
        printf("PWM configured on J11 Pin5 (F20): freq=%.1f Hz, duty=%.2f%% (period=%u, high=%u cycles @ 100MHz)\n",
               freq, duty, pl[0x38 / 4], pl[0x3C / 4]);
    } else if (strcmp(argv[1], "can_loopback") == 0) {
        volatile uint32_t *slcr = map_phys(fd, SLCR_BASE);
        volatile uint32_t *can  = map_phys(fd, CAN0_BASE);
        can0_enable_clocks(slcr);
        if (can0_init(can, 1) < 0) return 1;
        // Send standard 11-bit ID 0x123, DLC=8, Data=11 22 33 44 55 66 77 88
        uint32_t id  = (0x123U << 21);
        uint32_t dlc = (8U << 28);
        can[0x30 / 4] = id;          // TXFIFO_ID
        can[0x34 / 4] = dlc;         // TXFIFO_DLC
        can[0x38 / 4] = 0x11223344U; // TXFIFO_DW1
        can[0x3C / 4] = 0x55667788U; // TXFIFO_DW2 (triggers TX)
        usleep(5000);
        uint32_t isr = can[0x1C / 4];
        if (isr & (1U << 4)) { // RXNEMP
            uint32_t rid  = (can[0x50 / 4] >> 21) & 0x7FF;
            uint32_t rdlc = (can[0x54 / 4] >> 28) & 0xF;
            uint32_t dw1  = can[0x58 / 4];
            uint32_t dw2  = can[0x5C / 4];
            printf("CAN0 LOOPBACK PASS: ID=0x%03x DLC=%u DATA=%08x %08x\n", rid, rdlc, dw1, dw2);
        } else {
            printf("CAN0 LOOPBACK FAIL: SR=0x%08x ISR=0x%08x ESR=0x%08x\n",
                   can[0x18 / 4], isr, can[0x14 / 4]);
            return 1;
        }
    } else if (strcmp(argv[1], "can_tx") == 0 && argc >= 5) {
        volatile uint32_t *slcr = map_phys(fd, SLCR_BASE);
        volatile uint32_t *can  = map_phys(fd, CAN0_BASE);
        can0_enable_clocks(slcr);
        if (can0_init(can, 0) < 0) return 1;
        uint32_t sid = (uint32_t)strtoul(argv[2], NULL, 16) & 0x7FF;
        uint32_t b0  = (uint32_t)strtoul(argv[3], NULL, 16) & 0xFF;
        uint32_t b1  = (uint32_t)strtoul(argv[4], NULL, 16) & 0xFF;
        can[0x30 / 4] = (sid << 21);
        can[0x34 / 4] = (2U << 28);
        can[0x38 / 4] = (b0 << 24) | (b1 << 16);
        can[0x3C / 4] = 0;
        printf("CAN0 TX queued on J11 Pin3/4 (500kbps Normal): ID=0x%03x DATA=%02x %02x\n", sid, b0, b1);
    }
    close(fd);
    return 0;
}
