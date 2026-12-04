#!/usr/bin/env python3
"""l1_d geometry helper: 32B-line direct-mapped cache.

idx = PA[LB+4:5], word = PA[4:2], tag = PA[31:LB+5]  (LB=$clog2(LINES))
Usage: cache_geom.py <LINES> <hex-addr> [hex-addr ...]
"""
import sys


def geom(lines, pa, line_bytes=32):
    import math
    lb = math.ceil(math.log2(lines))
    idx = (pa >> 5) % lines
    word = (pa >> 2) & 7
    tag = pa >> (lb + 5)
    return lb, idx, word, tag


def main():
    lines = int(sys.argv[1])
    for a in sys.argv[2:]:
        pa = int(a, 16)
        lb, idx, word, tag = geom(lines, pa)
        base = pa & ~0x1F
        print(f"PA={pa:08x} LB={lb} idx={idx:3d} word={word} tag={tag:04x} "
              f"line_base={base:08x}")


if __name__ == "__main__":
    main()
