// board_stub.c -- minimal boot image: the ROM the synth/board flow uses by
// default (design.md sec.12 board bring-up; NOT part of the t-suite).
//
// Proves, in order and with zero assumptions beyond the RTL reset state:
//   1. boot + .data copy over wb_sdram (fw_entry.S bootloader);
//   2. UART TX at 115200 (banner bytes -- visible on real hardware);
//   3. SDRAM word + byte(RMW) read/write paths (scratch pattern);
//   4. CLINT mtime ticks (device decode + counter);
//   5. fw marker protocol (dram[0]=0, dram[1]=0x5A5A0000) -> tb gates.
// Then spins. ~100 ROM words: fits ROM_DEPTH 1024 with huge margin.
#include "lib.h"

__attribute__((section(".data.dram"), aligned(16)))
volatile uint32_t dram[1024];
uint32_t _stk_main[256] __attribute__((aligned(16)));
uint32_t _stk_m[256]    __attribute__((aligned(16)));
uint32_t _stk_s[256]    __attribute__((aligned(16)));
uint32_t _sav_m[16]     __attribute__((aligned(16)));
uint32_t _sav_s[16]     __attribute__((aligned(16)));

#define UART_BASE 0x10000000u
#define U_RBR     (UART_BASE + 0x0u)
#define U_LSR     (UART_BASE + 0x7u)
#define CLINT     0x02000000u
#define MTIMELO   (CLINT + 0xBFF8u)

static void tx(uint8_t c)
{
    while (!(rd8(U_LSR) & 0x20u))    // TEMT: THR empty (RTL drops busy writes)
        ;
    wr8(U_RBR, (uint32_t)c);
}

static void puts_(const char *s)
{
    while (*s) tx((uint8_t)*s++);
}

int main(void)
{
    uint32_t i, v;

    puts_("mythrv32 boot stub\n");

    // 2. SDRAM scratch: word path
    for (i = 0; i < 64; i++)
        dram[16 + i] = 0xA5000000u + i;
    for (i = 0; i < 64; i++)
        chk(1, dram[16 + i] == 0xA5000000u + i);

    // byte store -> wb byte-enable (RMW) path: other lanes must survive
    dram[100] = 0xAABBCCDDu;
    *(volatile uint8_t *)(0x80000000u + 4u * 100u) = 0x11u;
    chk(2, dram[100] == 0xAABBCC11u);
    dram[100] = 0;

    // 3. CLINT mtime free-running (CLK_HZ knob +1/cycle in sim too)
    v = rd32(MTIMELO);
    busy(200);
    chk(3, rd32(MTIMELO) != v);

    puts_("ok\n");
    fw_done();
}

void m_hnd_c(void) { }                  // shims reference these; unused
void s_hnd_c(void) { }
