#!/usr/bin/env python3
# clk_calc -- ECP5 EHXPLLL frequency check (specs/clock_gen.html formulas)
#   f_pfd = f_in / CLKI_DIV;  f_vco = f_pfd * CLKFB_DIV * CLKOP_DIV;
#   f_out = f_vco / CLKOP_DIV = (f_in / CLKI_DIV) * CLKFB_DIV
# VCO range 400-800 MHz, out 3.125-400 MHz, in 8-400 MHz.
import sys

def check(name, fin, ki, fb, op, cphase=None):
    fpfd = fin / ki
    fvco = fpfd * fb * op
    fout = fvco / op
    ok = 400e6 <= fvco <= 800e6 and 3.125e6 <= fout <= 400e6 and 8e6 <= fin <= 400e6
    print(f"{name}: in={fin/1e6} MHz ki={ki} fb={fb} op={op}")
    print(f"  f_pfd={fpfd/1e6} MHz  f_vco={fvco/1e6} MHz  f_out={fout/1e6} MHz  "
          f"{'OK' if ok else 'OUT OF RANGE'}")
    if cphase is not None:
        print(f"  CPHASE={cphase} (rule of thumb: op/2={op/2})")
    # derived board numbers
    por_us = 65536 / fout * 1e6
    led_hz = fout / 2**24
    print(f"  POR 65536 cyc = {por_us:.1f} us; LED hb[23] = {led_hz:.2f} Hz")
    return fout

if __name__ == "__main__":
    f = check("top.v clock_gen", 25e6, 5, 4, 30, cphase=15)
    print(f"  sysclk = {f/1e6} MHz")
    # what 25 MHz sysclk would require: keep ki=5, op=30 -> fb=5 (vco 750)
    check("alt 25MHz", 25e6, 5, 5, 30)
    # uart DL at 20 MHz
    for clk in (20e6, 25e6):
        dl = (clk + 8*115200) // (16*115200)
        actual = clk / (16*dl)
        print(f"UART @{clk/1e6}MHz: DL={dl} -> {actual:.0f} baud "
              f"({(actual-115200)/115200*100:+.2f}%)")
