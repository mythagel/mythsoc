#!/usr/bin/env python3
"""mmu_merge_calc.py -- can ONE mmu instance serve both core.v fetch (mmu_i)
and load/store (mmu_d) request streams without violating the design goal?

RTL/spec facts (citations in notes/mmu_dual_instance.md):
  - rtl/mmu.v: ONE REQ_I/VA_I/DONE_O port set; combinational TLB lookup
    over VA_I; "Sustained hit rate = 1 translation/cycle"; walks 1-outstanding
    -> hard cap: 1 new translation accepted per cycle per instance.
  - rtl/core.v: req_mmu and req_md are independent combinational signals
    (no mutual-exclusion term) -> both may assert the SAME cycle; fetch
    issues a translation every cycle (1-AHEAD mio/pav), EX issues one per
    mem op, with DIFFERENT VA/ACC/MODE (mode_d applies MPRV).
  - notes/design.md sec.7: goal "sustained 1 instr/cycle" (IPC 1) on
    all-hit fetch ("core IF relies on this for IPC 1"); walk latency
    hit=1, 4M=3, 4K=5 cycles (1-cyc slave).

Model: each retired instruction costs 1 I-translation + m D-translations.
Shared unit capacity = 1 translation/cycle; a walk occupying the unit for
W cycles stalls BOTH streams (hits included). Split instances: a D walk
never delays an I hit (walks still serialize on m2 by the grant arbiter,
captured by counting each walk's W-1 overhead once).

UPDATE 2026-12-03 (merge DONE, verdict of the model REJECTED):
The capacity bound above assumes both streams DEMAND (1+m) slots/cycle
in lockstep. They don't: fetch issue is gated by l1_i slot acceptance
(the FIFO + cache misses idle the port), and D translation overlaps the
multi-cycle EX window (req_md fires when the op enters EX; pa_wait only
extends if the PA is late). Measured, same firmware/TB, dual baseline vs
merged (cycles to pass marker): t04 +2, t06(Dhrystone) +1, t07 -25 of
~300k -> ~0.001% cost. See notes/mmu_dual_instance.md.
"""

HIT_SHARE = 0.999          # steady-state TLB hit rate (page-cross walks rare)
W4K = 5                    # design.md: 4K miss = 5 cycles

def ipc_shared(mem_per_inst, hit=1.0, walk=W4K):
    """Single shared instance: demand (1+m) slots/inst at 1 slot/cyc;
    every walk stalls both streams for walk-1 extra port cycles."""
    cycles = (1.0 + mem_per_inst) * (1.0 + (1.0 - hit) * (walk - 1.0))
    return 1.0 / cycles

def ipc_split(mem_per_inst, hit=1.0, walk=W4K):
    """Two instances: fetch stream needs 1 slot/inst uninterrupted by D
    walks; walks are still serialized on m2 -> total walk overhead spread
    over the critical (fetch) stream."""
    cycles = 1.0 + (1.0 + mem_per_inst) * (1.0 - hit) * (walk - 1.0)
    return 1.0 / cycles

def main():
    print("== All TLB hits (capacity bound) ==")
    print(f"{'mem/inst':>8} {'IPC shared':>11} {'IPC split':>10}   goal=1.0")
    for m in [0.0, 0.1, 0.2, 0.25, 0.33, 0.5, 1.0]:
        print(f"{m:>8.2f} {ipc_shared(m):>11.3f} {ipc_split(m):>10.3f}"
              + ("  OK" if ipc_shared(m) >= 1.0 else "  MISS"))

    print(f"\n== Realistic: 99.9% hit, 4K walks ({W4K}c) ==")
    for m in [0.1, 0.25, 0.5]:
        print(f"mem/inst={m:<5} IPC shared={ipc_shared(m, HIT_SHARE):.4f}"
              f"  IPC split={ipc_split(m, HIT_SHARE):.4f}")

    print("\nConclusion (SUPERSEDED 2026-12-03): the original text claimed")
    print("IPC < 1 for any nonzero mem mix -> two instances required. That")
    print("bound only applies if both streams demand (1+m) slots/cycle in")
    print("lockstep. Measured with the merged single mmu (port gated by the")
    print("accept window, D priority, owner-routed DONE, pav_pa):")
    print("  t04 475967->475969 (+2), t06 362102->362103 (+1), t07 286299->286274")
    print("  (-25) cycles of ~300-480k runs: ~0% IPC cost. Full regress green.")
    print("One MMU per hart is also the reference topology (~/dev/project/MMU).")

if __name__ == "__main__":
    main()
