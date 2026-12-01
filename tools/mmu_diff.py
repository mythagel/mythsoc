#!/usr/bin/env python3
"""mmu_diff -- lockstep equivalence proof for the mmu lookup rewrite.

Builds the differential bench (tb_bench/mmu_diff.v) with TWO mmu instances:
  * mmu_old  = golden pre-rewrite RTL (data/mmu_pre_rewrite.v), and
  * mmu_new  = the same golden run through tools/mmu_patch.py (the exact
    transform applied to rtl/mmu.v in session 28),
then simulates 8000 randomized Sv32 requests -- every PTE class (hit, 4M,
4K, A/D, perm, misalign, escape, reserved, invalid), 1-AHEAD and normal
REQ timing classes, GRANT blocking, mid-walk sfence -- comparing every
output and WB read per cycle. 0 DIFFs == the rewrite is behaviorally
equivalent to the golden (geometry L1W/L2W=4/8, bit-identical defaults).

Usage: python3 tools/mmu_diff.py [--quick N]   (quick = N requests)
Exit 0 on "ALL TESTS PASSED (lockstep equivalence)".
"""
import subprocess, sys, tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
GOLDEN = (HERE / "data" / "mmu_pre_rewrite.v").read_text()
BENCH = (HERE / "data" / "mmu_diff_tb.v").read_text()


def main():
    quick = None
    if "--quick" in sys.argv:
        quick = int(sys.argv[sys.argv.index("--quick") + 1])
    tmp = Path(tempfile.mkdtemp(prefix="mmudiff_"))
    old = tmp / "mmu_old.v"
    old.write_text(GOLDEN.replace("module mmu (", "module mmu_old (", 1))
    # mmu_new: run the patch transform over the golden
    args = [sys.executable, str(HERE / "mmu_patch.py"), str(old),
            str(tmp / "mmu_new_raw.v")]
    subprocess.run(args, check=True)
    new = tmp / "mmu_new.v"
    new.write_text((tmp / "mmu_new_raw.v").read_text()
                   .replace("module mmu #(", "module mmu_new #(", 1))
    tb = tmp / "mmu_diff.v"
    tb_src = BENCH if quick is None else BENCH.replace("n < 8000",
                                                       f"n < {quick}")
    tb.write_text(tb_src)
    exe = tmp / "mmu_diff.out"
    subprocess.run(["iverilog", "-g2005", "-s", "mmu_diff", "-o", str(exe),
                    str(tb), str(old), str(new)], check=True)
    r = subprocess.run([str(exe)], capture_output=True, text=True,
                       timeout=1800)
    out = r.stdout + r.stderr
    ok = "ALL TESTS PASSED (lockstep equivalence)" in out
    for line in out.splitlines():
        if line.startswith(("mmu_diff:", "ALL TESTS", "FAIL", "DIFF", "STUCK")):
            print(" ", line)
    print(f"mmu_diff: {'GREEN' if ok else 'FAIL'} (rc={r.returncode})")
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
