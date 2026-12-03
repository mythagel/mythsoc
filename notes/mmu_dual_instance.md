# MMU instances: dual (mmu_i+mmu_d) -> single merge (2026-12-03)

Task: merge mmu_d and mmu_i in core.v UNLESS two instances are needed.
VERDICT (this pass): **merged — ONE instance (mmu0) per core.** The
2026-12-01 evaluation (below, "two instances are required") was reversed.
RTL changed: rtl/mmu.v, rtl/core.v, tb/tb_mmu.v, tb/tb_fw.v.

## Why the reversal

1. **Reference topology.** ~/dev/project/MMU (Sv32 MMU, synthesized
   separately): one request port (`req_valid/req_ready`, vaddr,
   access_type), one TLB, one PTW. access_type selects the permission
   check, NOT a hardware path — translation itself is access-agnostic.
   Real single-hart designs share one MMU.
2. **Port demand was over-modeled.** The old calc assumed (1+m)
   translations/inst serialize on one 1/cyc port at IPC cost. Measured
   reality: fetch issue is already throttled by l1_i slot acceptance and
   D translation overlaps EX (req_md issues while the mem op sits in EX;
   pa_wait extends EX only when the PA is actually late). The L1 caches
   absorb the shared port; TLB hits leave the port idle most cycles.
3. **Measured IPC cost ~= 0** (same firmware, same TB, cycles from
   reset-release to pass marker; baseline = HEAD dual build):

   | test  | dual  | single | delta |
   |-------|-------|--------|-------|
   | t04 (53-chk Sv32 battery) | 475,967 | 475,969 | +2 |
   | t05 (SoC/UART)            | 174,56x | 174,558 | ~0   |
   | t06 (Dhrystone 100k iters)| 362,102 | 362,103 | +1 |
   | t07 (Sv32 hazard suite)   | 286,299 | 286,274 | -25 |

4. **Area/complexity win is real and permanent:** one TLB (L1 16e + L2
   256e arrays = the mmu's dominant cost; ~half the mmu LUTs gone off the
   LFE5U-25K budget) + m2 arbiter + GRANT/WANT/BUSY handshake deleted
   from both mmu.v and core.v.

## Merge architecture (rtl/core.v C7)

- mmu0 is the SOLE master of WB port m2 — walks self-start, no grant
  handshake (GRANT_I/WANT_O/BUSY_O/pend DELETED from mmu.v).
- Shared REQ port arbitration (D priority):
  `mmu_rdy = !(mio|md_mio|d_mio|d_md) || mmu_done`  — issue only in the
  accept window (S_IDLE, or the S_RESP 1-AHEAD edge; mmu.v ignores REQ
  mid-walk, so this gate is load-bearing: no request is ever dropped,
  and a lost window just re-issues from idle).
  `gnt_d = mmu_rdy`; `req_md_g = req_md && gnt_d`; req_mmu carries
  `!req_md_g` + `mmu_rdy`. VA/ACC/MODE muxed by winner (sf_now routes
  exma_res for page-granular SFENCE).
- DONE is owner-routed: `fresh_mmu = mmu_done && mio && !(d_mio||flush)`,
  `fresh_md = mmu_done && md_mio && !d_md`. Uniqueness follows from the
  invariant: at most ONE live request (flags set only on accepted issue;
  d_mio/d_md carry flushed-but-walking residue through the discard).
- **PA_O clobber fix (t05 deadlock):** the held fetch PA lives in a
  registered copy `pav_pa` (latched at fresh_mmu, same condition as
  pav_f), and l1_i consumes `pa_use = pav ? pav_pa : mmu_pa`. Naive
  design keyed fetch on live PA_O -> gnt_d had to exclude fetch windows
  -> `pav held <-> pa_wait <-> D needs port` cycle = livelock. With the
  PA registered, `gnt_d = mmu_rdy` alone is safe.
- satp/MPRV: I and D still present different ACC/MODE per request
  (mode_d = MPRV?MPP:priv); one-at-a-time issue serializes them without
  losing either semantic.

## Evidence

- tb_mmu 71 (unit, grant ports gone), tb_core 54, tb_c8 36,
  t01..t07, soc 16, soc_sdram 7, board_sim 7 — full `make regress`
  GREEN 2026-12-03 (20/20 targets).
- t07 is now the strongest shared-port stress (Sv32 hazards + sfence vs
  concurrent walks) and it *gained* 25 cycles.

---

## SUPERSEDED — 2026-12-01 evaluation (kept for the record)

Original verdict: two instances required; argument was (a) req_mmu and
req_md can assert the same cycle with different VA/ACC/MODE so a shared
port drops one request, (b) re-tagging DONE_O for two consumers is new
control complexity, (c) tools/mmu_merge_calc.py capacity model predicted
IPC < 1 for any nonzero mem mix, (d) design.md/core.md stated per-side
TLBs. (a)/(c) were wrong in practice: gating issue on the accept window
loses no requests (re-issue from idle), and the model ignored L1/EX
overlap — hence the measured ~0 IPC cost. (b) is solved by the
owner-routed DONE + one-live-request invariant above. (d) was this
project's own prior choice, not a constraint; the reference MMU shows
one-port sharing is the normal design.
