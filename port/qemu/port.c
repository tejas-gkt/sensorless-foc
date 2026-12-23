/* QEMU "mps2-an386" (Cortex-M4F). Console on its first UART. The timer counts at
 * 25 MHz; with "-icount shift=5" an instruction takes 32 ns, which is 0.8 counts. */
#include <stdint.h>
#include <stdio.h>
#define REG(a) (*(volatile uint32_t *)(a))

int main(void);
uint32_t port_ticks(void)
{
    static int on;
    if (!on) {
        on = 1;
        REG(0x40000008u) = 0xFFFFFFFFu;
        REG(0x40000004u) = 0xFFFFFFFFu;
        REG(0x40000000u) = 1;
        REG(0x40004010u) = 16;
        REG(0x40004008u) = 1;
    }
    return ~REG(0x40000004u);
}
int _write(int fd, const char *p, int n)
{
    (void)fd;
    for (int i = 0; i < n; i++) {
        while (REG(0x40004004u) & 1u) {}
        REG(0x40004000u) = (uint8_t)p[i];
    }
    return n;
}
