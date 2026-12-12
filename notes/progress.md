# progress

## 2026-12-12 (session 32) - review: clockgen + lint triage (no RTL changes)
- Baseline: lint + `make regress` 19/19 GREEN; tree clean, HEAD bb838e3.
- New tools/clk_calc.py (rule 2): EHXPLLL freq check per specs/clock_gen.html.
- F19 RESOLVED (user): keep 20 MHz -- 25 MHz not timing-closed (PNR_FREQ
  default already 20). Docs/comments fixed: design.md sec.1 note, top.v POR
  "~3.3 ms" + LED "~1.19 Hz" (@20 MHz). SDRAM params @25 MHz conservative
  (safe) at 20 MHz.
- F20 FIXED: rst |= ~clk_locked (2FF-synced in clock_gen); top.v comments
  updated. Not covered by regress (top.v not simulated); make synth verifies.
- F21 (synth audit): wb_sdram integer `b` shared comb+SEQ -> yosys 64
  conflicting-driver warnings (pre-existing, confirmed on HEAD). FIXED:
  SEQ uses own `rb`. plic.v: `integer n` shared SEQ+2 comb -> constant-
  driver warnings. FIXED: per-process nr/np/ne (module scope, Verilog-2001
  safe; in-block ints rejected by iverilog). All other integer users
  audited single-process. Re-verify: synth (0 warnings) + regress GREEN.
- Lint triage: all warnings benign/intentional (details in review.md sess-32
  section). CLINT map + wb_ic decode re-verified conforming vs design.md.
- Regression green noted: tests pass != correct (user reminder); review is
  RTL-vs-spec driven.

## 2026-12-05 (session 31) - 16550 NS16550A rewrite: full pass
- rtl/16550.v rewritten against opencores reference (see notes/uart_fix.md
  for map/deviations). tb_16550: 84 checks GREEN. Consumers updated:
  tb_soc.v/tb_soc_fw.S (16-cycle bit, FCR=0x03 before IER), t03 (FCR trig
  write), t05 (trigger/THRE semantics ALL PASS), board_stub/demo (LSR
  0x5 idle). board_sim GREEN (stale t_fw_stub.hex order-only trap: rebuild
  hex after .c edits).
- t03 chk49 hunt: added wr8(FCR) shifted layout and exposed s_phase arm
  race: mtimecmp=t+30 lead < arm-path retire time (4 WB stores ~6 cyc
  each through ma_wait) -> meip overlaps tail, int_fire legitimately
  fires on clean non-branch retire BEFORE the unresolved `j s_wait3`
  (mepc = the j). RTL sound; test lead raised to t+120 (deterministic:
  s_wait3 spin is non-terminating). t03 PASS.
- FORENSICS LESSON: first VCD pass decoded a STALE tb/t_fw_t03.hex run
  against the current elf -> phantom "-2 word line corruption" in s_shim
  region. Sync-check hex vs bin (word-by-word) BEFORE analyzing traces.
  Makefile chain is correct; the staleness came from hand-run vvp from
  an older tree state.
- Full regress rerun pending this session's edits (launch: make regress).

## 2026-12-04 (session 30) - t04 regression hunt (session-29 L1 restructure)
- REPRO (make t04): FAIL FW-timeout @ 800k cyc (WDT), no marker. State:
  priv=S scause=12 sepc=6c, mcause=15 mepc=17c8 (= m_shim `sw t0,8(t2)`,
  t2=_sav_m=0x80005840; mtval=80005848). dram[16]=4 [17]=15 [18]=80005848
  [19]=17c4 -> trap #4 = chk52 (VA_U load pf 13) entry; its m_shim save
  store to the IDENTITY-MAPPED 4M page (VA[31:22]=0x200, pt0[0x200] =
  V|R|W|X|A|D -- can never fault) took cause 15 -> save storm (each
  re-entry faults in the prologue; records frozen).
- Analysis: wb_ic ACK/RDAT routing is sound (per-slave 1-owner sm[];
  ack-in-order). Fault must be a spurious mmu verdict on the D request.
- tb/tb_fw.v +DMON/+FMON/+FETMON iterations: FMON logs D-side mmu REQs,
  PTE walk reads, TLB fills, dumps L1/L2 + stops at the FIRST mmu FAULT
  with va_r[31:22]==0x200. (FMON kept; FETMON window-dump removed.)
- +MMON boot-phase observation: .bss clear = ~31k D REQs (satp=0 m0) --
  normal; storm is much later (repro1 hit it before 800k cycles).
- STORM ROOT CAUSE (FETMON per-edge dump @t=0x6eae0..0x6eafe): req_md fired
  on an mmu DONE edge that was ALSO a flush edge (I-DONE + store-PF trap
  same cycle). mmu accepts the D REQ at the S_RESP 1-AHEAD edge, but
  md_mio<=flush?0 clears ownership and d_md's `&& !mmu_done` forces 0 ->
  untracked ORPHAN walk. mmu_rdy=1 mid-walk then let req_mmu fire (silently
  dropped: REQ only latches in S_IDLE/S_RESP), and the orphan's DONE was
  owner-routed to the live mio fetch -> VA/PA mispairing: fetch of 0x17b8
  refilled from PA 0x80000040 (DRAM trap-record line) -> instr 0x1 at
  m_shim -> cause-2, mret mid-handler with stale t2 -> cause-15 save storm.
- FIX 1 (rtl/core.v): `req_md` gated with !flush (req_mmu already had it;
  symmetry). Storm gone; residual FAIL chk(24) (dram[0]=80000018).
- chk(24) ROOT CAUSE: same-edge CSR visibility race. 32B I$ lines put
  `csrs sstatus,SUM` (0xbec) and the next `lw VA_U` (0xbf0) in ONE line ->
  no fill bubble: csrs sits in MA (mstatus commits at edge M0) exactly
  while the lw in EX issues req_md (mmu latches REQ_I at that same edge
  and the hit/walk check samples the PRE-edge SUM_I=0) -> spurious
  cause-13 on the first SUM load. HEAD escaped only because 16B lines
  split 0xbec/0xbf0: the refill bubble delayed the request past commit.
- FIX 2 (rtl/core.v): mmu REQ permission inputs take post-edge-EFFECTIVE
  values: mstatus_eff/satp_eff mux in the committing csr_wr_attempt's new
  value (mirrors the flop: 0x300 merge, 0x100 SSTATUS-masked merge, 0x180
  FFCFFFFF) when a write to mstatus/sstatus/satp lands on the request
  edge; mode_d/MPP read mstatus_eff too. priv changes cannot hit the
  window (trap/xret redirect => flush gates both REQs). No issue-gate
  delay => no deadlock vs csrs-held-in-MA under pa_wait.
- STATUS: t04 PASS (wall ~5 min, ends ~t=0x6fxxx). Fixes are core.v-only;
  l1_i/l1_d/wb_ic paths audited sound (fills returned correct data; the
  corrupt DONE paired a mis-issued REQ).

## 2026-12-04 (session 29)
- L1 RESTRUCTURE: 32-BYTE LINES (user spec: 4 KiB total, line = 32B = 8
  words). Both l1_i and l1_d: LINES param now counts 32B lines (default
  128). Geometry LB=$clog2(LINES): index PA[LB+4:5], word-in-line PA[4:2],
  tag PA[31:LB+5] (20b @ LB=7). Lines never cross a 4KiB page (32B|4KiB).
- l1_d.v: load miss = FULL fill (8 sequential WB B4 reads; fill_r/wc,
  per-beat word write, requested word captured at its beat, v/tag on last
  beat) -> 1-cyc slave lat 17 (=3+2*7; DELAY=2: 25). Store: unchanged
  no-allocate WT single write (lat 3); hit merges SEL lanes into
  mem[idx][PA[4:2]] word. Device PAs strict pass-through (ADR keeps
  PA_I[1:0]; fills force {adr_r[31:5],wc,2'b00}).
- l1_i.v: same fill (unconditional, I$ never sees device PAs); INVAL_I
  unchanged (core holds inval_p until idle -> long fills covered).
- tb_l1_d 46 checks GREEN (fill beat log, same-line word hits, byte-merge
  BEEF0002->ABEF0002, no-alloc via 8 STBs, mid-fill rst, device/ROM, b2b
  incl. same-line word switch). tb_l1_i 34 checks GREEN (17/25 lat, set-
  independent addrs, same-line hits, b2b).
- Param sites: core.v/soc.v/top.v LINES_I/D=128; Makefile CACHE_LINES=8
  (board 256B = 8x32B, byte-parity); tb_soc_sdram G_LN 128/8.
- tools/cache_geom.py: idx/word/tag/line-base calculator (all tb addrs
  planned with it; never by hand).
- REGRESS: all green EXCEPT t04 (Sv32 battery): trap storm inside
  m_hnd_c -- handler's own dram store (VA 0x80005848) takes spurious
  cause-15 (store PF) while MPRV=1; dram[16]=4 [17]=15 [18]=80005848
  [19]=17c4; stuck priv=S, scause=12 sepc=6c. INVESTIGATING (+MMON).

## 2026-12-03 (session 28)
- SINGLE-MMU MERGE (reverses 2026-12-01 dual-instance verdict; topology ref
  = ~/dev/project/MMU: one req/ready port, one TLB, one PTW per hart).
- rtl/mmu.v: GRANT_I/WANT_O/BUSY_O + pend register DELETED (one instance is
  the sole m2 master, walks self-start). tb_mmu .GRANT_I removed; 71/71.
- rtl/core.v: mmu_i+mmu_d -> ONE mmu0. Shared REQ port: mmu_rdy accept-window
  gate (idle OR 1-AHEAD DONE edge; issue only there -> no dropped requests,
  lost window just re-issues), D priority (gnt_d=req_md&&mmu_rdy; req_mmu
  carries !req_md_g), VA/ACC/MODE winner mux, owner-routed DONE (fresh_mmu
  = done&&mio&&!..., fresh_md = done&&md_mio&&!d_md; invariant <=1 live req).
  m2 arbiter mux removed (m2_* driven by mmu0 directly). C4/EX/MA consumers
  switched mmd_* -> routed mmu_*.
- DEADLOCK lesson (t05 livelock: mio/pav held <-> pa_wait <-> D wants port):
  fetch PA must NOT depend on shared PA_O stability -> registered pav_pa
  copy latched at fresh_mmu; l1_i .PA_I(pa_use = pav?pav_pa:mmu_pa). With
  that, gnt_d = mmu_rdy alone (the naive !pav clobber guard is what hung).
- tb_fw/tb_mmu hierarchy renames (sed mmu_i/mmu_d -> mmu0; beware substring
  hits: mmu_done got mangled to mmu0one, fixed).
- MEASURED (baseline = HEAD dual build, same t06/t04/t07 hexes, cycles to
  pass marker): t04 475967->475969 (+2), t06 362102->362103 (+1),
  t07 286299->286274 (-25) -> ~0 IPC cost. The 12-01 capacity model assumed
  lockstep (1+m) demand/cycle; L1 acceptance + EX overlap make that wrong.
- Full make regress GREEN (20/20 targets). Docs updated: design.md sec.7,
  core.md (item 9 + interfaces + C7 list), mmu_merge_calc.py conclusion,
  notes/mmu_dual_instance.md rewritten as merge decision record (old verdict
  kept, marked SUPERSEDED).
- Debug hygiene: temporary tb/tb_dbg_t05.v probe missed tb_fw's +LOOP txd->rxd
  mux, so its "check 35 FAIL" was a TB artifact, not RTL — mirror ALL tb_fw
  config when instrumenting.

## next
- Commit the merge (all changes uncommitted).
- Optional: synth size check (soc/board variants) to bank the freed mmu LUTs.

## 2026-11-28 (session 27)
- NEW rtl/wb_sdram.v: pipelined Wishbone SDRAM controller for M12L64322A(2S)
  @25 MHz — replaces wb_sdram_ctrl+dram_adapter plan (design.md 6a). Speaks
  wb_ic slave protocol natively. ARCH: 2-entry queue, 4-slot speculative
  read ring + chase pointer, posted full-word writes, RMW byte writes,
  REFRESH FSM w/ device-side drain, fast-path STB-cycle serve (incl.
  capture-edge bypass straight from DQ bus).
- tools/sdram_calc.py (datasheet -7 worst-case -> cycle counts, --vh header
  gen; Makefile rule regenerates tb/sdram_params.vh) + TB S0 cross-check.
- tb/tb_wb_sdram.v: independent device model w/ timing (RAS/RC/RP/RFC/MRD/
  ref-window), coherency, DQ-contention, WB-protocol assertions. S0-S10:
  41 checks ALL PASS. Measured: cold rd 8 cyc; 16-wr stream 33 cyc (2.06/
  word = interface ceiling); 16-rd prefetch stream 38 cyc (2.375 incl ramp);
  refresh + 400-op random stress clean. verilator --lint-only -Wall clean.
- Bring-up bugs (all in RTL/TB, found only by sim — rule 3 payoff):
  * command truth table was memory-wrong in BOTH RTL+TB; fixed from
    datasheet SIMPLIFIED TRUTH TABLE (ACT=011 RD=101 WR=100 PRE=010
    REF=001 MRS=000, RAS/CAS/WE).
  * registered strobe decode added a phantom cycle -> comb decode of cmd_r.
  * Hz-form localparam math silently overflowed 2^31 (S0 caught); MHz form.
  * ring dedup: chase re-armed onto in-flight slots (wasted fills) ->
    ch_dup skip + keep-lead re-arm policy + stream-break flush; head RD
    gated against pending ring slot (no redundant C_RD).
  * PRE-burst guard keyed on ring slots -> keyed on DEVICE-side ts_rd
    window (ring flush cannot erase an outstanding burst).
  * refresh deadlock: in-flight chains must complete even while ref_due;
    comb priority in-flight > drain > fresh-issue.
- Makefile: sdram target wired into TESTS/regress. Full `make regress`
  (16 benches) re-run pending this session's tail.

## 2026-11-28 (session 26)
- POLICY (user): test code in C/C++ -- assembly ONLY where required (crt0,
  trap shims, CSR/sfence/ecall inline asm, raw-encoding blobs). Recorded in
  design.md sec.10. tb_c8.S/tb_core.S stay as RTL-block asm golden benches;
  t01/t02 stay (encoding IS the test). C8-Sv32 half of sec.12 -> NEW C
  battery tests/t07_sv32_haz.c (was "C8 program under satp" re-run).
- t07_sv32_haz.c: S-mode, satp on; C8 T1-T24 hazard patterns re-expressed as
  C dataflow (volatile load chains) + MMU-specific passes: cold-TLB load/use
  d=1 (walk parks MA mid-chain), sf_all between items, 4K alias windows ->
  scratch pages (+4M mega alias +identity coherence triangle), ld->fptr->jalr,
  I-side ROM 4K-alias calls (walk+refill mid call-chain), asid1 rerun.
  Handlers record+skip; FINAL check: trap counts must be 0.
- t07 GREEN (45 fw chk, 286,299 cyc, WDT 500k): cold-TLB ALU d=1..4 chains
  over DOUBLE serialized walks, load-use per width (LW/LB/LH/LBU/LHU),
  st->ld / st->st b2b, ld->branch across 8 cold pages, ld->jalr, mul chains,
  CSR d=1 (sscratch), 32-iter loop (walk every 4th load), same-reg b2b
  overwrite, varied ALU mix; alias triangle (identity/4K/mega same-PA
  interleaved RMW); I-side ROM 4K-alias calls (nested g2(g1()), link chain
  across 2 walks); asid1 re-run pass res2==res1.
- LLVM lessons (recorded in-file): div-by-0 / INT_MIN-div / x/-1 are C UB --
  -O2 FOLDS them (objdump: zero DIV emitted via C operators; even
  udiv==0xFFFFFFFF folded to a DIVISOR compare). asm-where-required
  DIV/REM/DIVU/REMU block (chk 18-24) -- objdump-verified real instrs.
  -Wparentheses fires on `a == b ^ c` (== binds looser).
- t07 bring-up failures were ALL test bugs (no RTL finds): chk5 mirror dropped
  its own +1; E seed 0xC0C00004+i collided with the pg0 match constant (pg2);
  chk7 head-arithmetic slip (0xFFFFC0FF*2 &mask = 0xFFFF81FE -- python
  corrected me, rule 2). Debug affordance: pass results -> dram[24..31]
  (tb_fw dumps 0..115).
- Makefile: t07 wired (target + vvp -DWDT=500000 + images + fw gates);
  tb_fw.v doc-comment t01..t07.
- MMON proof-of-intent (+MMON run): 174,821 I + 23,843 D translation REQs,
  104 D-fills incl asid=1 4K entries at the alias window, 47 SFENCE commits;
  satp=0 REQs only in the M boot phase.
- FULL REGRESSION ALL GREEN (15): mmu l1_i l1_d wb_ic 16550 clint plic
  core(54) c8(36) t01..t07 soc(16).
## next
- synth yosys->nextpnr-ecp5->ecppack (+fmax 25/60/80 gate); board lpf;
  README + peripheral docs.

## 2026-11-28 (session 25)
- BUILD: scripts/*.sh -> top-level Makefile (git rm scripts/core_asm.sh,
  fw_asm.sh, fw_build.sh, dry_build.sh, soc_asm.sh, regress.sh; scripts/ keeps
  link.lds). Targets: make regress (continue-on-fail, ALL GREEN summary),
  one bench per name (mmu l1_i l1_d wb_ic 16550 clint plic core c8 t01..t06
  soc), make images (ROM/goldens only), make clean. Knobs: OUT (default
  /tmp/opencode/regress), WDT_SEC, RUNS (t06 -DDRY_RUNS; flag change is NOT
  auto-detected -> touch tests/dry1.c). Toolchain pinned CC=clang/llvm-nm/
  objcopy/objdump (make predefines CC=cc; needs riscv32 target).
- Flows preserved 1:1: core_asm (clang -c/-Ttext=0 link -> bin -> emu32
  golden + irq .vh, grouped target `&:` for multi-output); fw_asm (fw_tb.o
  links FIRST); C-fw (fw_entry+test+fw_traps via link.lds + _start/dram/
  symbol gates + 16KiB ROM gate + fw_ranges SPAN check); dry (+objdump
  call-fidelity gates, build/dry/ so flag sets don't collide with build/c/);
  soc_asm. tb_fw.vvp: hex is a RUN dep ($readmemh at sim time); core/c8 .vh
  goldens are BUILD deps (compile-time `include). tb-hardcoded artifact
  paths kept (tb/*.hex/*_exp.vh/*_irq.vh); all .o/.elf/.bin -> build/.
- tools/bin2hex.py new: the inline bin->word-image python shared by 3 scripts
  (AGENTS rule 2: tool, not copy-paste). tools/emu32.py embeds its input bin
  path in the .vh header -> committed tb/tb_core_exp.vh + tb/tb_c8_exp.vh
  header lines now read "from build/tb_*.bin" (comment-only; all hex images
  byte-identical to pre-migration, verified by md5 after make images -B).
- Doc-comment refs updated: tb/tb_c8.v + tb/tb_soc.v build stanzas -> `make
  c8`/`make soc`; tb/tb_fw.v -> make t01..t06; tests/fw_tb.S, t05_soc.c.

## 2026-11-28 (session 24)
- t06 Dhrystone (design.md sec.10 F) GREEN: tests/dry.c/dry2.c/dry.h/dry_lib.c
  (Dhrystone 2.2a port, freestanding libc) + tests/dry1.c driver (RUNS=5,
  dram[40]=loop cycles, [42]=runs; tb_fw +DUMP -> tools/dmips.py).
  Result: 2480 cyc/run, 0.229 DMIPS/MHz, 5.7 DMIPS @25 MHz. No FPU,
  RV32IM + 1-cyc-hit L1s + in-order 5-stage => expected ~0.23 class.
- Root-caused the t06 hang to TWO independent bugs (VCD forensics with new
  tools/vcd_xfirst.py --after/--ctx; first X: VA 0x8000_68D4 Ch_1_Glob):
  1) MISSING BOOTLOADER (gap, not RTL bug): wb_ram boots X; C needs .data
     image copy + .bss zero. Fixed properly (board-relevant): scripts/link.lds
     rewritten (.bss NOLOAD @0x8000_0000 with KEEP(*(.data.dram)) FIRST so
     dram[] stays exactly at 0x8000_0000; .data PROGBITS VMA after .bss,
     LMA = right after .text in ROM; __data_start/__data_end/__data_load/
     __bss_start/__bss_end); tests/fw_entry.S = copy loop + zero loop before
     sp/main; fw_build.sh/dry_build.sh objcopy .text+.data + symbol gates.
     Affects t03-t06 (all C tests); t01/t02 asm path unaffected.
  2) RTL WRITEBACK DROP (core.v): rf_we_w had !stall -> on flush&&stall edges
     (redirect source in exma + killed mem op parked in ID) the WB-stage
     producer's result was silently lost (t06: lw a0;jal callee -> callee got
     STALE a0 -> X-address loads -> fetch death ~40k cyc later). Fix: drop the
     !stall term (stall-cycle re-writes are idempotent: mawb holds; in-order
     WB keeps ordering). MA/WB latch keeps its (!stall || flush) term -- BOTH
     needed together. Negative-verified via C8-T25.
- C8 +T25 guard (36 checks): cold-load producer + taken jal + killed lbu
  (stall source); slot33 x10=0xBEEF, slot34 jal link vs emu32 golden;
  re-adding !stall FAILS both. LLVM IAS lessons: li rd,sym±N rejected for
  forward/cross-absolute refs -- C8 idiom = store to scoreboard, golden checks.
- tb_fw.v XGUARD made ALWAYS-ON (trip on X rf-write or X in fetch-control
  regs): X-contamination classes now fail fast, not livelock.
- t04 WDT 300000->800000 (regress.sh): NOT a break -- bootloader .bss zero
  adds ~215k cyc (30,722 words x ~7, write-through); t04 completes at
  475,967 cyc. Confirmed via +HB trace (was still in 0x40-0x4c zero loop).
- FULL REGRESSION ALL GREEN: mmu l1_i l1_d wb_ic 16550 clint plic core(54)
  c8(36) t01 t02 t03 t04 t05 t06 soc(16).
## next
- C8-Sv32 on-core; synth yosys->nextpnr-ecp5->ecppack (+fmax); board lpf;
  README + peripheral docs.

## 2026-11-27 (session 23)
- FULL RTL REVIEW for correctness/spec-conformance (all rtl/*.v vs specs/
  text extracts). Findings + spec citations in notes/review.md (F1..F16);
  fixes landed, suite re-run pending record below.
- REAL BUGS fixed (core.v):
  (F1) req_l1 had NO !t_fault gate: a faulted translation arriving while
    stall=1 or FIFO-space-limited (syn needs !stall) issued a cache READ of
    the faulted PA -> response enqueued as a NORMAL insn -> cause-12 fetch
    fault silently lost, garbage executed. Same 1-ahead invariant as the
    t05 inval_p lesson.
  (F6) SFENCE.VMA never refetched younger pre-sfence fetches -> stale
    mapping could execute (spec ordering = implicit refs of SUBSEQUENT
    instrs; priv.txt 11994/12067). Now self-redirects to pc+4 (no I$
    INVAL - PA-keyed lines stay valid, TLB re-walks).
  (F5) U-mode SFENCE.VMA executed + flushed instead of trapping illegal.
  (F-companion) fence.i/sfence are no longer interrupt points: old code
    let int_fire coincide -> commit suppressed while epc=pc+4 SKIPPED the
    fence (session-22 "re-executes" comment was wrong; interrupts never
    rewind epc). fence_commit gates int_fire.
  (F2) interrupt cause hardcoded 0x8000_000B/0x8000_0009; now picked from
    the pending vector with spec priority (M: MEI11>MSI3>MTI7>SEI9>SSI1>
    STI5; S: SEI9>SSI1>STI5). Non-delegated SSIP -> mcause=1; sip-driven
    SSI -> scause=1. Pins-only paths (all current tests) unchanged 11/9.
  (F3) CSRRS/CSRRC write-attempt keyed on rs1 VALUE -> csrrs rd,RO,x5 with
    x5=0 wrongly legal. Now rs1 FIELD != x0 (unpriv 6.1 Table 7).
  (F4) SYSTEM f3=111 decoded as CSRRCI -> reserved -> illegal.
  (F7) mtvec/stvec kept bit1 of MODE -> MODE=2/3 storable; force [1:0]=0.
  (F8) mstatus bit9 (SPV/WPRI) writable -> must be read-only 0 (priv 2.3.1);
    MSTATUS_WMASK 0xe1baa->0xe19aa, SSTATUS 0xc0322->0xc0122.
  (F9) xRET MPRV: mret must clear ONLY when MPP!=M (was always); sret must
    ALWAYS clear (y=SPP<M; was never).
  (F10) sip (0x144) write case missing -> S-mode could not write SSIP.
  (F12) satp PPN[21:20] WARL-masked to 0 on write (32-bit PA platform).
- mmu.v (F11): PPN[21:20]!=0 TRUNCATED (a1/a2c/leaf PA) -> wrapped into
  real memory (could build bogus mappings). Now faults: satp REQ guard +
  PTE decode (w1_bad/r_bad_i) -> page fault, no walk, no fill. Design
  intent was already escape->fault; RTL wrapped.
- plic.v (F13): enable bit0 hardwired 0 (spec ch.6). t05 chk72 updated.
- clint.v (F14): msip/sstip/mtip bits 31:1 read 0 (priv 3.2 msip bit
  format). tb_clint group 11 retargeted (unaligned/lane-merge onto the
  mtimecmp pair, bit0-format checks added).
- wb_rom/wb_ram (F15): ACK_O/DAT_O now reset (WB B4 3.1.1 defined state;
  rst port was unused).
- LATE-DAY finds (surfaced by t04 guards):
  (F17) sf_typ classified sfence from OPERAND VALUES; spec 12.1.7.5 keys on
    rs FIELDS: `sfence.vma x0, xN` with xN=0 is an ASID-0 fence (G
    survives), old RTL treated it as sf_all. Baseline t04 chk38 passed only
    via a dirty-PTE writeback-timing accident (re-walk saw the stale l0a[8]
    line). Fixed in core.v; t04 chk38 now genuinely exercises it.
  (F18) req_mmu could issue while a flush-killed walk was STILL IN FLIGHT
    (mio cleared by flush, mmu.v drops REQ during a walk) -> request lost,
    fpc advanced -> HOLE: instruction never fetched (observed: s_shim
    entered at +4, auipc skipped, handler t2 garbage). Added !d_mio gate
    (symmetric to D-side !d_md). Unmasked by the F1b held-fault pause.
  t04 NEW GUARDS: chk54 (F1: div stall + boundary fetch fault), chk55/56
    (F6: page-boundary sfence + fall-through into REMAPPED next page ->
    stale FIFO insn must be refetched; blob encodings tool-verified,
    a6=x16 lesson learned), s_n expectations shifted +1 (chk30-32).
- tools/emu32.py updated IN LOCKSTEP (F2,F3,F4,F7,F8,F9,F10,F12 + mip/sip
  reads now include pins (emulated model diverged from RTL) + sfence U
  illegal). core(54)/c8(34) goldens regenerate + PASS.
- verilator lint: 0 UNOPTFLAT/circular (F1..F6 add no comb loops;
  fence_commit/int_fire/fi_now are mutually exclusive by construction).
- reviewed-CLEAN (no change): wb_ic grant/pop/return, wb_ic_mfifo races,
  fetch pav/lio/discard algebra, forwarding chains (d=1..3 + lf/cs),
  divider FSM+abort, TLB fill victim policy, sf-pending vs fill, m2
  grant arbiter, MMU perms/A-D/Svade, PLIC gateway/claim/complete,
  16550 lane-gated decode + trigger irqs.
- suite (final RTL): mmu l1_i l1_d wb_ic 16550 clint plic core c8 GREEN;
  t01..t05 + soc GREEN (fill results after re-run) + lint clean.
- next: dhrystone (sec.10 F), C8-Sv32 on-core, synth yosys->nextpnr-ecp5->
  ecppack, board lpf, README.

## 2026-11-27 (session 22)
- t05 SoC/interconnect battery GREEN (94 checks) + fence.i/Zifencei RTL
  landed (session-21 WIP closed). FULL SUITE GREEN (13 targets).
- THE REAL BUG this time (rtl/core.v fetch): fence.i/mret/sret hold
  (inval_p) gated req_l1 ONLY. Held-INVAL window let req_mmu 1-ahead run:
  translation A arrives (pav/pc_pav latch) but can't be consumed; next
  response B arrives -> req_l1 issues on B's PA while pc_l1 mux takes the
  STALE pc_pav (pav?pc_pav:pc_mmu) -> {pc,data} MISPAIR: A orphaned (auipc
  never fetched), jalr's word executes stamped auipc's pc with ra=stale
  0x1C -> target (0x1C-0x768)&~1 = 0xFFFFF8B4 -> null-region illegal-instr
  scan -> mepc wraps FFFFFFFC+4=0 -> _start rerun -> second-pass chk57 on
  first-pass CLINT values (mtc=...F0, pendb=0xC04 residue was the tell).
  FIX: req_mmu gated by !inval_p too (fetch pauses fully during hold;
  1-ahead invariant = fresh response MUST be same-edge consumable).
  Located by tools/fip_ring.py + tb_fw +FIP ring (24-cyc fetch/forward
  dump, permanent, plusarg-gated).
- t05 test fixes (NOT rtl): chk16 rd32(CLINT+0xFFFF) was an UNALIGNED load
  -> core traps cause 4 correctly -> use aligned unmapped word 0x8000.
  E6a multi-byte FIFO order: poll DR per byte is useless (DR sticky since
  byte0 until pop) -> gate on TEMT (sets same tick edge as rx_push,
  16550.v:100/165) then DR. E6b: E5's wr8(IER,0xFF) blip pulsed the irq
  LEVEL (ier[1]->irq, 16550.v:203) -> src1 IP latched (gateways latch
  regardless of enable/threshold; IP held until claim) -> drain claim/
  complete before trig-level test.
- X-lesson reused: wb_ram is X; t05 zero-inits dram[16..19]/touched[]
  before RMW/branch use (my NOFI bisect probe itself bit this: load of
  unwritten dram[512] -> branch-on-X -> DIFFERENT fake hang; bisect
  probes must not read .bss).
- tools/instr_enc.py: verilog-encoded RV32I words for self-mod tests
  (fence.i=0x0000100f verified); tools/fip_ring.py: FIP log annotator.
- suite: mmu(71) l1_i(28) l1_d(31) wb_ic(25) 16550(21) clint(36) plic(24)
  core(54) c8(34) t01(378) t02(33) t03(61) t04(53) t05(94) soc(16) GREEN.
- next: dhrystone (sec.10 F), C8-Sv32 on-core, synth yosys->nextpnr-ecp5->
  ecppack, board lpf, README.

## 2026-11-27 (session 21)
- t04 MMU GREEN (53 fw checks) + FULL SUITE GREEN. Closed the session-20
  handoff (found WIP: t04_mmu.c drafted, m2 walk-arbiter half-landed,
  tb_fw with one-off T29/IMON debug hacks).
- REAL RTL FIXES (both live bugs on the shared-m2 dual-walker path):
  (1) TLB fill victim policy: raw min-stamp OVER ALL WAYS let a fill evict
    a JUST-FILLED valid entry while the set had invalid ways: sfence keeps
    stale stamps on invalidated ways; the 4-bit wrap made the newest entry
    the numeric min (t04 chk42: asid1 fill clobbered the asid0 AL3 entry ->
    re-walk -> pgD). FIX rtl/mmu.v fw1/fw2: INVALID way first (lowest
    index), else min stamp among valid. design.md sec.7 + mmu.v header
    updated to the actual policy (FIFO-within-set + invalid-first; hits do
    NOT refresh stamps).
  (2) m2 arbiter GRANT hole (WIP gated only S_IDLE starts): S_RESP 1-ahead
    REQ accept entered S_W1S WITHOUT GRANT_I -> both walkers could STB m2
    the same cycle -> lost/mis-routed PTE reads. FIX: S_RESP miss latches
    ctx, steps to S_IDLE+pend iff !GRANT_I. Arbiter (core.v, WIP verified):
    grant_d=!mmi_busy, grant_i=!mmd_want&&!mmd_busy (D-priority; BUSY=
    st!=S_IDLE incl S_RESP; pend retries) -> at most one STB/cycle, no
    lost req, no deadlock (walks never wait on the other walker).
- tb_mmu M8 REWORKED (71 checks now): old "asid0 miss again" depended on
  the buggy eviction luck (asid1 fill evicting the L2 asid0 entry). New M8:
  sf_all start -> known capacity -> asserts asid0 first miss, asid1 same-VA
  miss (keying), asid0 SURVIVES the asid1 fill, asid1 same-page alias hit,
  0x2004 new-page miss per asid + asid0 hit. NOTE: 0x100C is NOT a new page
  (same 4K page as 0x1004, tag VA[31:14]) -> second-page tests use 0x2004.
- t04 chk51 TEST FIX (not RTL): mstatus.MIE==0 after mret is NOT spec -
  mret does MIE<-MPIE and the MPRV-battery mret chain left MPIE=1 (priv
  3.1.7: mret sets MPIE<-1). Assertion -> "no new M trap + MPP==U".
  Harmless either way: mie/sie CSRs are 0 so interrupts stay masked.
- tb_fw.v monitors generalized (permanent, plusarg-gated): +MMON (both-side
  MMU REQ[hit,asid,satp,pc]/DONE[fault,cause]/fills[l1i,l2i,tag,asid,pa,
  sz,g]/sfence), +TLBDUMP (all valid entries both TLBs both sides at end),
  +BUSMON TRP/XRT lines carry mstatus now; full 32-GPR dump on fail;
  deleted the hardcoded T29/IMON one-offs. Tools kept: tools/pa_word.py
  (PA->DRAM word idx), tools/xcscan.py.
- tb_fw check-count note: prints "ALL TESTS PASSED (1 checks)" - tb_fw
  counts only the FW-pass marker; real check count = max chk() in the .c
  (53 for t04).
- suite: mmu(71) l1_i(28) l1_d(31) wb_ic(25) 16550(21) clint(36) plic(24)
  core(54) c8(34) t01(378) t02(33) t03(61) t04(53) soc(16) ALL GREEN.
- next: t05 (sec.10 E fw battery), dhrystone (F), C8-Sv32 on-core, synth
  yosys->nextpnr-ecp5->ecppack, board lpf, README.

## 2026-11-26 (session 20)
- t03 C PORT COMPLETE: session-19 HANDOFF closed. FULL suite green incl.
  t03 (61 fw checks): mmu 59, l1_i 28, l1_d 31, wb_ic 25, 16550 21,
  clint 36, plic 24, core 54, c8 34, t01 378, t02 33, t03 61, soc 16.
- THE REAL BUG (was NOT the .S P9 livelock cause, found while debugging
  the C port): core.v ID-side forwarding priority. cs_a/cs_b (CSR-in-MA
  term) outranked the younger d=1 idex term. Pattern csrr a0,csr@MA ||
  lui a0,imm@EX || mv a2,a0@ID: consumer got the OLD csr_rdata instead of
  the lui result. In t03 s_hnd_c this zeroed the scoreboard base -> M/S
  hist stores landed at PA 0x190 (ROM alias) / 0xF40C0E80. Fix: gate
  cs_a/cs_b with !idex_wr_a/!idex_wr_b (rtl/core.v ~554-600 + comment).
  Loads immune: ma_wait parks the pipe so lf_a never coexists with a
  younger idex match; CSRs don't park. Trap-entry redirect shifts the
  csrr@MA||lui@EX alignment -> only the S handler hit it, m_hnd_c escaped
  (clang didn't reuse rd in its csrr chain).
- C8 T24 regression guard (tb/tb_c8.S/.v): the exact pattern above,
  slot32 = 0x80000007. NEGATIVE-verified: un-gating cs_a/cs_b makes T24
  fail (got 0xC0FFF5). c8 now 34 checks.
- HW SEMANTICS learned (drove the P9 restructure, RTL all correct):
  (1) int_fire requires a NON-branch clean retire (core.v:959
  !branch_committed). A 2-instr spin (lui-hoisted lw; branch-back) commits
  ONLY branches -> a pending seip is masked for the whole loop (~36 ticks
  observed: src10 latched at t+21, entry delayed to t+60 = the src6
  deadline, so the claim saw a 6/10 prio tie and returned low ID 6).
  Spin loops in tests MUST be >=3 instrs with a non-branch retire
  (e.g. counter addi; lw; bne). WM()'s lw;beq spin can delay (never
  lose) M-mode entries; kept but documented.
  (2) Trap replaces the NEXT instruction: interrupt epc = interrupted
  PC+4, and a store scheduled before that PC has NOT retired (mode-3
  csr_set(MIE) mid-shim -> re-entrant M trap inside m_shim overwrote
  mepc -> context corruption storm. m_hnd_c mode 3 must NOT set MIE:
  trap entry cleared it, mret restores MIE<-MPIE, so src3 fires on the
  first post-mret retire = p10 WM loop. Same rule made msip-arm-in-main
  wrong (replaced the dram[99]=2 store -> handler read stale 0): arm it
  in s_phase right after the SIE csrs.
- t03 P9 final design (deterministic, HW-verified): main drains stale ctx1
  IP (src10 latched by P3-P6 MTIP arms) via CLAIM1/COMPLETE loop; s_phase:
  SIE csrs -> msip arm (M#12 replaces csrs, mode 2 mret re-executes it,
  that retire IS the S1 entry, epc 0x1104); s_wait2 arms stimecmp t+60
  (MTC_OV first, then STC_HI=0 - order matters: reversed leaves
  stimecmp={0,0} between the WBs -> instant src6 fire) + MTIP=1;
  S-hist {2,6,10} with epcs proving timing; s_wait3 diverted by src7
  mode 4 -> after_s (EN0 restore claims ctx0-disabled ip[11] once);
  p10 mret-into-interrupt. Note: .S oracle's {2,6,10} was coincidental,
  never HW-verified; C version keeps it as tie-break outcome.
- tb_fw.v monitors (permanent): +BUSMON (CLINT CW/CR bus ops, scoreboard
  RW changes, TRP/XRT trap+xret events), +DMON extended (pc= on L1REQ,
  DM-MDREQ/DM-MDDONE VA/PA/mode - this localised the forwarding bug to
  s_hnd_c's store window), +MTCMON, +TRACE (ENT lines label M/S from
  dram[20] - cosmetic: S entries print 'M' once m_hist_n>0, ignore).
- C fw framework (new, committed): scripts/fw_build.sh (clang -target
  riscv32-unknown-elf -march=rv32im -O2 + scripts/link.lds: dram[] first
  at 0x8000_0000) + tools/fw_ranges.py build gate (verifies every
  in_range() SPAN against linked ELF symbol sizes) + tests/fw_entry.S
  (M/S stacks) + tests/fw_traps.S (m_shim/s_shim full-context save) +
  tests/lib.h + tests/t03_intr.c. tests/t03_intr.S deleted (port source:
  git 40f0f3a).
- next: t04 (MMU/Sv32 on SoC, tools/ptmap.py), t05 SoC e2e, dhrystone,
  C8-Sv32 on-core, synth yosys->nextpnr-ecp5->ecppack, board lpf, README.

## 2026-11-25 (session 19)
- "Investigate and fix the hang" (t03): COMBINATIONAL LOOP FOUND + FIXED,
  residual t03 issue handed off (see bottom).
- Symptom: t03 (first fw test with PLIC meip/seip LIVE) -> vvp 100% CPU,
  sim TIME frozen (not just slow): first ~10k cyc at normal rate, then zero
  progress forever; RC=124 on every timeout. Loopback (+LOOP) NOT involved
  (no-LOOP run freezes identically). Pipe was advancing right up to the
  freeze (~cyc 13681, P9 S-phase) -> zero-delay delta storm, not a logical
  deadlock (re-verify: HB deltas + VCD, don't assume).
- Detection: `verilator --lint-only --timing -Wall -Wno-fatal -top soc
  rtl/soc.v rtl/core.v rtl/mmu.v rtl/l1_i.v rtl/l1_d.v rtl/wb_ic.v
  rtl/wb_ic_mfifo.v rtl/wb_rom.v rtl/wb_ram.v rtl/16550.v rtl/clint.v
  rtl/plic.v` -> `%Warning-UNOPTFLAT ... Circular combinational logic:
  'soc.core0.stall'` (rtl/core.v:96). Verilator's static comb-loop detector;
  iverilog has no equivalent (a loop only "works" if it happens to settle;
  odd-inverter loops oscillate when a state-dependent input goes live).
  Pre-existing benign notes: BLKLOOPINIT "delayed assignment to array
  inside for loops" on mmu/l1 arrays (keep -Wno-fatal).
- THE LOOP (rtl/core.v): stall -> pa_wait -> !pa_now_c -> fresh_md ->
  !flush -> flush -> int_fire -> !stall. Closes ONLY when int_fire is live
  (pending PLIC int + MIE/SIE) -> why t01/t02/soc (no live ints) were
  green. FIX: fresh_md = mmd_done && !d_md (drop !flush). A flush's dead
  op is discarded by flush-clearing md_pv/d_md/exma_mem_q (exma_df_q
  gated by idex_v); fresh_md needs no !flush. Flush-cycle behavior: 1
  fewer pa_wait cycle on a dead op (harmless, fq flushed anyway).
- Forensics tools (now in tree): tb/tb_fw.v +VCD ($dumpfile
  /tmp/opencode/tb_fw.vcd + $dumpvars core0/ic0/s2uart/s3clint/s4plic) +
  tools/vcd_last.py <vcd> <keep> [substr...]: per-sample changes +
  cumulative value table at the (frozen) last timestamp. VCD parse gotchas
  baked into the tool: $var fields = [type width id name] (id may be a
  bare '#'), do NOT partition header on first '#' char, 1-bit changes are
  "<v><id>" without space.
- LESSON: on "hang" check sim-time progress FIRST (VCD last-# or HB wall
  time). Rate crawl vs frozen-time vs zero-delay storm are different
  beasts; this one was storm #3 (sessions 16/17 had storm+crawl classes).
  Verilator lint is cheap and should be run on any stall-class hang.
- HANDOFF (next agent, t03): rtl fix is in; full suite green except t03
  (ran: mmu l1_i l1_d wb_ic 16550 clint plic core c8 t01 t02 soc). t03
  now PROGRESSES (P1-P8 checks all pass; no fw_fail) but livelocks in the
  P9 S-phase: fpc repeats an 11-HB (~22000 cyc) period of handler hops
  (0xa74/0xbf4/0x75c/0xab8 = m_hnd/h_mret/s_hnd/s_code region, priv
  S/M bouncing) at ~1.4k cyc/s, no WDT marker. P9 arms: stimecmp via
  0x02004004 overlap word, sstip, mtip fan-out 10/11, msip M-from-S,
  sret/mret MPP juggling, SIE=0->1 gate, EN0 0x88A->0x8A restore, and
  expects s_count=3 (ids 2,6,10) + m_count 14 + 1 more M entry (11,
  latched while ctx0-disabled). Suspects: (a) h_stmr clears
  stimecmp_hi(0x4008) with -1 -> word 0x1002 = stimecmp_hi ONLY? (it is:
  ADR word idx 0x4008>>2=0x1002; OK) but stimecmp_LO (0x4004) still
  T2+60 with mtime>>T2+60 -> src6 REFIRES forever if the S handler never
  runs after SIE=1 ordering slips; (b) mret-into at sret of s_code
  (MPP=M set at 0x740?) re-arms msip at the sret; (c) PLIC ctx1 claim
  vs complete ID. Repro: scripts/regress.sh t03 (or vvp +LOOP +HB);
  instrument s_hnd entries (s_count/s_hist) via VCD or DRAM.
- Files: rtl/core.v (1-line fix + comment), tb/tb_fw.v (+VCD; +HB/+LOOP/
  +DUMP already WIP), tools/vcd_last.py (new), tests/t03_intr.S +
  tb/t_fw_t03.hex + scripts/regress.sh t03 target (WIP, committed for
  handoff).

## 2026-11-23 (session 18)
- tb_soc 16/16 GREEN. Two real RTL bugs found by the end-to-end p2 echo phase:
  (1) l1_d CACHED DEVICE READS (load-miss filled any line incl. PLIC/UART/
      CLINT): stale claim skipped the atomic IP-clear -> interrupt storm,
      DRAM[6]/[8] clobber, sim crawl (X-poison + storm). FIX: cacheable
      window = DRAM PA[31:22]==10'h200 or ROM ==10'h000 ONLY; devices are
      strict pass-through (never hit, never fill). design.md sec.7 updated.
      tb_l1_d +D12 group (dev ld on bus twice w/ changed ram value, no-evict
      on set collision, dev st to bus, uart/clint on bus): l1_d now 31 checks.
      (2) 16550 WRITE DECODE not SEL-lane gated: sb to THR also wrote
      IER<=DAT[15:8] (replicated 0x5A -> ier=0b10 -> THRE irq STUCK HIGH);
      byte_ofs>=5 writes could spuriously hit THR (TX start). FIX: register
      x accessed iff x[2]==ADR[2] && SEL_I[x[1:0]] (aligned 4-reg window,
      lane L -> reg {grp4,L}); read side rebuilt as lane-mux rb0..rb3 (same
      aligned-window semantics the core uses: loads sel=1111 + lane extract).
      tb_16550 rewritten to core-protocol access helpers wr_reg/rd_reg +
      new U17 (THR st keeps IER/FCR, irq stays low) + U18 (SCR st starts no
      TX): 21/21 green.
- t02 irq-cnt expectation: handler counter is shared -> 3 (uart,echo,msip).
- scripts/regress.sh covers everything; FULL SUITE GREEN: mmu l1_i l1_d(31)
  wb_ic 16550(21) clint plic core(54) c8(33) t01(378) t02(33) soc(16).
- lesson (worth repeating): "hang" was really 100x slowdown from storm+X;
  add sim-time heartbeat BEFORE theorizing; probe observable state per-cycle
  (WB transaction log + exma instr) localized both bugs in ~2 runs.
- next: t03_intr.S (sec.10 C: PLIC priority/threshold/claim-complete, CLINT
  mtimecmp M+S timer, sstip->S sw, mtip fan-in (10->S,11->M), nested M->S),
  t04_mmu.S (sec.10 D on SoC via tools/ptmap.py), t05_soc.S (sec.10 E),
  dhrystone (F), C8-Sv32, synth+bitstream, board lpf, README.

## 2026-11-23 (session 17)
- CSR-FORWARDING BUG FOUND + FIXED (rtl/core.v): csrr rd,csr (rd!=0) consumed
  by the NEXT instruction (d=1) or one-after (d=2) latched alu_res/exma_res =
  the CSR op's ALU PASS output (rs1, usually x0), NOT csr_rdata (which only
  materializes at MA->mawb). t02's interleaved csrr/sw handler exposed it:
  mepc/mtval stored 0. Repro probe: /tmp/opencode/t02p.S (trace: producer at
  idex on consumer's operand-latch edge -> d=1 term picks alu_res).
  FIX mirrors the load path: (a) lu_ld_ex extended to idex CSR writers with
  rd==rs1/rs2 (hold consumer 1 cyc in ID, bubble idex); (b) new cs_a/cs_b
  terms forward csr_rdata directly from exma (checked BEFORE alu_res term).
  CSR ops never stall EX (no div/pa/mem), so exma CSR rd == "writeback source"
  for exactly one cycle: the consumer's ID->EX edge. t02 C5-style passes BOTH
  handler styles now; T9 added (mscratch d=1 store, d=2 ALU, d=2 store).
- scripts/regress.sh: full-suite runner (mmu l1_i l1_d wb_ic 16550 clint plic
  core c8 t01 t02 soc). GREEN: c8 33, core 54, t01 378, t02 33, all modules.
  scripts/core_asm.sh: skip empty --arm-m/--arm-s (c8 has no irq labels).
  tb_fw.v: +DUMP plusarg + ALL TESTS PASSED marker (regress.sh grep).
- tb_soc status: boot phase p1 (ier, RX 0x2A -> claim -> DRAM[6], count=1)
  PASSes; then ZERO sim-time progress after `loop = 1` (TXD->RXD mux): HB
  (#100us sim) never fires, clock edges stop -> zero-delay delta storm in the
  loopback path (not OOM; vvp 100% CPU; also killed an earlier t01 loopback
  run the same way). tb/tb_soc.v now has PROBE blocks on txd/rxd_t changes.
  NOTE earlier theory (TX-on-read) REJECTED: reg0_wr already WE-gated.
  Next: read PROBE log -> find the oscillating signal (suspect 16550 irq->
  PLIC ip edge-triggered re-pend loop, or uart TX start/tick interplay with
  rxd sampling the *same* wire txd drives).
- TB checkpoint lesson: iverilog $display cannot print a whole memory
  (vpiMemory error at RUNTIME, silent if never hit); print elements.

## 2026-11-23 (session 16)
- Firmware suite started (design.md sec.10). Framework `tests/fw_tb.S`:
  _start sets x1=DRAM base; j _fw_test; fw_done writes DRAM[0]=result,
  DRAM[1]=0x5A5A0000 marker LAST; fw_fail: result=0x8000_000N. GOTCHA:
  bare labels in LLVM .S are LOCAL -> `.globl fw_done/fw_fail` required.
  Harness `tb/tb_fw.v`: -DROM_HEX='"<hex>"' per test; -DWDT=N overrides
  watchdog (default 300000; a 1M-cycle WDT is minutes of wall time -
  bounded wait + dump is the way); timeout dump prints
  fpc/exma_pc/mcause/mepc/priv + DRAM[0..31].
- t01_isa.S (sec.10 A): GENERATED by tools/isa_gen.py (378 checks):
  ALU/shift/I-type/branches/jal/jalr/loads/stores/M-ext/forwarding.
  ALL 378 GREEN on the SoC via tb_fw (~9.5k cycles).
  Every failure this session was a GENERATOR bug, not core (rule 2):
  * sgn(): `v>>W` checked bit 32 (never set) -> must be `v>>(W-1)`.
  * c_sll/c_srl/c_sra given signed Python ints: >> on negative =
    arithmetic; normalize w32() first.
  * mulh/mulhsu/mulhu must be (prod)>>32, not low-32.
  * div/divu b==0 -> quotient ALL-1 for ANY dividend (unpriv Table 11:
    "quotient of division by zero has all bits set"); rem->dividend.
  * AUIPC: my expected 0x104 was wrong; core correct: U-type imm sits in
    insn[31:12] BIT POSITION; added value = insn&0xFFFFF000. Probe
    dram[16]=0x100004 == (0x100<<12)+4 confirmed. A transient "fix" to
    core.v was REVERTED; rtl/core.v has zero diff vs HEAD.
  * load tests read offsets 0..3 = RESULT BLOCK (X!). Reading X ->
    beq taken=X -> flush=X -> whole pipe latches X forever (proven with
    per-cycle TT/MA traces). Fixed: data words at 64/68/72 (w16..18);
    tests never read the result block; handler never reads unwritten mem.
  * final `j fw_done` must `li x2,0` first (chk leaves x2 nonzero ->
    result=0x1234 looked like failure).
- TB-side X-init gotcha: `integer pc;` is X at t=0 -> `pc % 250 == 0`
  is X -> checkpoint always-block NEVER PRINTS (earlier "silent 90 s"
  mystery = dead print block + long watchdogs, NOT vvp slowness; real
  speed ~20M ps/s). Init TB counters (`integer pc = 0;`). Same lesson
  class as C7's pram-X note.
- tb_soc.v rewritten: bounded waits (ier / mem[9]==1 / sentinel, caps
  200k/200k/400k) + dump_state() on stuck + fpc/exma_pc in timeout print.
  tb_soc_fw.S: boot checks + IRQ phases (PLIC src1 UART RX irq with TB
  injecting 0x2A on rxd, loopback txd->rxd for the 0x5A echo, CLINT
  msip->src3, mtime monotonic; handler latches mcause/mepc; results
  DRAM[5..13]). RUN NOT YET CONFIRMED: last launch was detached and got
  killed; log /tmp/opencode/tb_soc_run.log was empty.
  => RESUME FIRST: rebuild + run tb_soc; expect 14 checks green
  (SOC-sentinel, dram0..5, rx1-byte, loop-echo, irq-cnt, msip-done,
  mtime-mono, mcause, mepc). Firmware/hex already built OK
  (scripts/soc_asm.sh; 109 words).
- t02_traps.S (sec.10 B) WRITTEN (30 checks: ebreak/M-ecall/.word 0/
  csrw misa(RO)/mis ld/mis st/delegation S via medeleg=1<<3 + mret->S +
  ebreak->s_hnd + ecall->m_hnd returning to M via MPP<-M).
  CURRENT FAILURE: chk3 - m_hnd records mcause=3 OK, m_count=1 OK, but
  mepc and mtval read 0 (dram[17]/[18]). mret worked (test continued).
  KEY DIFF vs C5's m_hnd in tb_core.S (49 green checks there): C5 does 3
  BACK-TO-BACK csrrs then stores; t02 interleaves `sw` (first-ever stores
  to w16..19 = l1_d MISS + 3-cycle MA stall) BETWEEN the csrrs.
  Next steps (in order):
   (1) restructure t02 m_hnd to C5 style (3 consecutive csrr into x19/
       x20/x21, stores after) and rerun. If green -> real RTL bug:
       csrr result corrupted when an earlier store's l1_d miss stalls
       MA (suspect: rd/csr_rdata sampling on the stall/done cycle, or
       the stalled csrr re-latching while mld_done pulses). Then fix
       core + re-verify C5/C8/t01 regressions.
   (2) if still failing: TB trace of mepc write at trap entry (exma_pc
       value at the entry edge) vs the csrr read cycles.
- Files this session: tools/isa_gen.py (new), tests/fw_tb.S,
  tests/t01_isa.S (generated), tests/t02_traps.S, tb/tb_fw.v,
  tb/tb_soc.v, tb/tb_soc_fw.S(+hex), scripts/{soc_asm.sh,fw_asm.sh}.
  rtl/ UNCHANGED (git diff clean for rtl/core.v).
- AFTER t02: t03_intr.S (sec.10 C, real PLIC/CLINT in SoC - pins are
  driven by HW now, no +define arming), t04_mmu.S (sec.10 D, use
  tools/ptmap.py), t05_soc.S (sec.10 E), dhrystone (sec.10 F), full
  suite regression, then synth/board/docs as before.

## 2026-11-23 (session 15)
- SoC peripheral tests (next from session 14): tb/tb_soc_fw.S rewritten +
  tb/tb_soc.v extended (14 checks). End-to-end interrupt paths through the
  SoC (M-mode, PLIC ctx0):
  - p1: TB drives 0x2A on rxd -> 16550 RX -> irq -> PLIC src1 -> EIP[0] ->
    meip -> core take (mcause 0x8000_000B) -> m_hnd: PLIC claim (read),
    pop FIFO byte -> DRAM[6], complete (write).
  - p2: TB loops txd->rxd once p1 consumed; firmware TX 0x5A -> RX echo ->
    DRAM[8] (verifies TX engine + loopback RX through the same irq path).
  - CLINT msip -> PLIC src3 -> handler clears msip, DRAM[10]=1.
  - mtime monotonic (DRAM[7] < DRAM[11] across a delay loop).
  - m_hnd latches mcause/mepc -> DRAM[12]/[13] on every take.
  - scripts/soc_asm.sh: clang -c + ld.lld (-Ttext=0 -e _start) + objcopy
    + bin->hex python (1 word/line).
  - Gotchas: wb_ram mem NOT pre-zeroed (X) -> firmware must zero-init
    handler-written words (count/marker) before IER/mie/MIE; handler must
    store full words (sb leaves X lanes -> TB full-word checks fail).
    LLVM: csrsi GAS 2-op form rejected (use csrrsi rd,csr,uimm); bnez
    label with a REGISTER NAME (s1/s2/x1) mis-parses (use l1/... names).
- next: firmware suite tests/*.S (lib.S framework + per-section tests A-F,
  generic tb/tb_fw.v: plusarg ROM hex, DRAM result block protocol),
  full suite, synth (yosys/nextpnr/ecppack), board lpf, docs.

## 2026-11-23 (session 14)
- C8 Bare GREEN (33 checks): dense hazard/forwarding regression. tb/tb_c8.S
  (clang) + tb/tb_c8.v, 23 controlled RAW patterns, DRAM scoreboard
  (words 0..31) + final RF checked vs tools/emu32.py golden (tb/tb_c8_exp.vh).
- CAUGHT + FIXED a real d=1 load-use bug (the reason C8 exists): the consumer
  immediately after a load got the load's ADDRESS (alu_res = idex_a), not the
  loaded data. For d=1 the consumer is in EX when the load reaches MA, so it
  latched operands one cycle too early from the load-in-EX (whose alu_res is
  the address); lf_a+ma_wait only covers d=2 (consumer in ID when load in MA).
  FIX: lu_stall = consumer(ID) reads a load in EX(idex). Hold consumer in ID
  (stall_if = stall | lu_stall, used by ifid + deq + bypass) and bubble idex
  (idex_v<=0) so it re-latches when the load is in MA w/ mld_done (lf_a). The
  producer load keeps advancing (stall EXCLUDES lu_stall -> no deadlock).
  tb_core (C1-C7, 54 checks) re-run green after the fix.
- IPC measured (probe benches, probe_*.v in /tmp/opencode/c8): frontend
  delivers 1 instr/cyc on hits (the "1/cyc on hits" claim holds -- l1_i is
  1-WORD lines, so a cold straight-line program is all MISSES, not the hit
  path; a tight loop that revisits lines shows steady-state hit delivery
  1/cyc). Steady-state tight-loop COMMIT IPC = 0.667 (taken-branch redirect
  overhead on a no-prediction in-order core; expected).
- SoC top DONE (sim): rtl/wb_rom.v + rtl/wb_ram.v (WB B4 RAM/ROM slaves) +
  rtl/soc.v (core -> wb_ic -> {ROM,DRAM,16550,CLINT,PLIC}; PLIC IRQ fan-in +
  EIP->core meip/seip per design.md sec.3). tb/tb_soc.v + tb/tb_soc_fw.S:
  firmware boots from ROM, uses DRAM (store/load/mul/div/loop), writes a
  sentinel; TB polls the sentinel then checks DRAM 0..5 (7 checks green).
  Proves the full SoC datapath (ROM fetch -> wb_ic -> DRAM) works.
- next: SoC peripheral tests (UART loopback, CLINT mtime, PLIC irq->core
  meip/seip), then firmware test suite (tests/*.S), full suite, synth.

## 2026-11-22 (session 10)
- C2 GREEN (20 checks): M-ext single-cycle mul (dedicated signed-product
  wires - iverilog ?: signed pitfall) + 34-cyc restoring divider (EX stall;
  1 load + 32 iter + 1 D_DONE; D_DONE cycle alu_res = final -> EX/MA capture).
  Div-zero/overflow = 1-cycle special path (Table 11: quo all1/dividend).
- FETCH redesign: 1-slot resp buffer insufficient (DONE pulse overwritten
  during long stalls -> lost instructions, proven by trace). Now 4-deep
  in-order fetch FIFO {pc,data} w/ bypass + space-gated issue; sustained
  1 instr/cyc on hits; guard check C-fifo-no-ovf.
- FORWARDING redesign (the big one): EX-input forwarding ONLY works for
  fixed 1-cyc spacing. With fetch bubbles (every cold miss) the producer is
  in mawb at the consumer's ID->EX latch edge -> rf sample = pre-write value
  (write is the SAME edge) -> stale operand, no forward source left.
  FIX = ID-side mux at operand latch, sources youngest-first:
  idex(alu_res, d=1; safe for mul/div: latch only on !stall edges) /
  exma(d=2) / mawb(d=3) / rf(d>=4). C1 never caught this (dist>=4 + x0s).
- next: C3 (branches/jal/jalr, MA redirect, fetch discard on flush).

## 2026-11-22 (session 11)
- C3 GREEN (27 checks): branch/jal/jalr resolved in MA (no prediction);
  redirect loads fpc + flush kills younger (ifid/idex) + fetch-discard
  flags d_mio/d_lio drop stale in-flight mmu/cache responses; FIFO emptied;
  divider aborts if flushed while running (stale-D_DONE would capture
  garbage into EX/MA - guard `if (flush && is_div) ds<=D_IDLE`).
  C3 bugs found via trace: (a) req_l1 fired with STALE pav on the flush
  cycle -> gated !flush; (b) d_lio missing `&& !l1_done` clear -> stuck
  discard, fetch dead after 2nd loop iteration.
- BUILD FIX: clang -c leaves R_RISCV_BRANCH relocs ZERO-FILLED in .o bytes;
  objcopy -O binary without linking => every branch offset 0 (self-loop!).
  scripts/core_asm.sh now links with ld.lld (-nostdlib -Ttext=0 -e _start).
- emu32: BRANCH/JAL/JALR + halt-on-self-loop exit.
## 2026-11-22 (session 12)
- C5 GREEN (49): CSR+trap+delegation+S-mode. Bugs: mscratch/mepc reg collision
  (0x340 wrote the mepc reg - split regs); fetch FIFO fq_w/fq_r NOT reset on
  flush (only fq_c) -> post-trap stream corruption; CSRRS/RC merge missing in
  RTL MA write path (wrote raw src) - masked earlier by zero-old bits.
- C6 GREEN (54): interrupts: meip/seip pins armed by TB on retire-PC match
  (PC_ARM_M/S from llvm-nm -> tb_core_irq.vh), mirrored by emu --arm-m/-s;
  take at MA on clean sequential retire (epc=pc+4); M>S priority; mideleg
  routing; MIE/SIE gates; handler consume=csrw mie,0 (polarity bug found via
  trace); s_hnd csrc sie/sstatus. emu bug: int_deliver SPP write clobbered by
  base-m reuse.
- Golden window now 128 DRAM words (trap records + C4 data).
- next: C7 Sv32 on: fetch fault->synthetic-cause path (cause rides fq/idex/
  exma), mmu_d fault -> 13/15, sfence.vma SF pulse + 1-cyc req-hold, MPRV
  eff-mode mux, tools/ptmap.py page tables, emu Sv32 via mmu_addr.translate.

## 2026-11-22 (session 13)
- C5 (49) + C6 (54) + C7 (54) GREEN, full suite green. Core now RV32IM
  + M/S/U + traps + delegation + PLIC-pin interrupts + Sv32 (4K/4M, asid,
  sfence, A/D-faults, SUM/MXR/MPRV) — RTL == emu32 golden bit-exact on a
  618-instruction bare-metal program with 18 synchronous + 2 interrupt
  traps and 12 translated accesses.
- C7 bugs: pram 1MB + zero-init ($readmemh leaves X holes -> phantom X
  faults); mmu_addr bits() PPN mask 18b->22b (PA>=0x4000_0000 truncated);
  fetch syn-marker path: pav/pav_f replacement algebra (held-vs-fresh);
  Verilog has NO 0x literals (32'h..); md_pv_f missing reset entry.
- emu32 = full arch model now (CSR/trap/int windows --arm-m/s, Sv32 --pt,
  records via mexp window). scripts/core_asm.sh: clang+ld.lld+llvm-nm+ptmap.
- next: C8 (IPC measurement + dense RAW chains + final regression pass).

  entry; load data forward direct from l1_d DATA_O at DONE; width/sel).

## 2026-11-22 (session 9)
- C1 GREEN: rtl/core.v (IF/ID/EX/MA/WB, fetch=mmu_i->l1_i 1-ahead ctrl,
  regfile 2R+2W, EX/MA+MA/WB forwarding, RV32I straight-line ALU) +
  tb/tb_core.v (7 checks: 31-reg golden vs tools/emu32.py of clang-assembled
  tb/tb_core.S, x0, WB protocol/idle). Flow: scripts/core_asm.sh =
  clang -c -target riscv32-unknown-elf -march=rv32i -> llvm-objcopy -O
  binary -> emu32 golden .vh + $readmemh hex.
- FIXED l1_i/l1_d: miss DONE sat in W_RESP -> REQ on a miss's DONE cycle was
  IGNORED (core lost a request: fetch deadlock). W_RESP folded into W_IDLE
  (DONE=1cyc pulse via default-0 reg; DATA_O held until next REQ). Both TBs
  re-run green. l1_d had the same latent bug (would hit it in C4).
- iverilog -g2005 GOTCHA (probe /tmp/opencode/sra_probe.v): `$signed(x)>>>sh`
  INSIDE a `?:` chain evaluates WRONG (logical not arithmetic); keep signed
  ops on dedicated wires, ternary selects only.
- iverilog gotchas hit again: task $monitor hierarchical refs; use dut.sig.
- emu32.py = reference model (sign-extend 12-bit imm; mask every w on store;
  python `not x & 1` precedence trap -> use (x & 1) == 0).
- LESSON: golden-vs-DUT mismatches localized via one python tool check,
  never mental math (caught emu s() double-sign-extend + RTL SRA via probe).
- next: C2 (M-ext: single-cycle mul via dedicated signed-product wires;
  32-cycle iterative div w/ EX stall; Table 11 div-zero/overflow semantics).

## 2026-11-21 (session 8)
- core task decomposed -> notes/core.md (8 ordered pieces C1-C8, each RTL
  increment + TB group, green-before-next). Strategy: full datapath built
  once (mmu x2 + l1_i + l1_d + regfile + 5-stage pipe + csr/trap/int state),
  C1-C6 tested M-mode Bare (MMU identity), C7 Sv32, C8 regression.
- Grounded in spec via new tools:
  - tools/extract_tables.py (pdfplumber): clean RV32I Table 13 (40 instr),
    RV32M Table 15 (8 ops), mcause Table 16 / scause Table 37 cause codes.
  - tools/csr_list.py: parses priv Ch.19 CSR listing -> addr/access/name.
    Captured machine+supervisor CSR set for C5.
  - tools/misa.py: misa reset for RV32IM = 0x40001100 (MXL=1 bits[31:30],
    M=bit12, I=bit8; spec 3.1.1 alpha-index A=0..Z=25).
- Resolved spec questions for C5: mtval (priv 3.1.16): pf/misaligned/
  access-fault on fetch/load/store -> VA; ebreak -> VA; illegal -> 0 (instr
  bits optional, skip v1); ecall/other -> 0. Reset (3.4): mode=M,
  MIE=MPRV=MBE=0, PC=0, mcause=0, rest 0.
- design.md sec.12: core line expanded to C1-C8 sub-checklist (notes/core.md).
- next: C1 (if/decode/ALU straight-line) + tb group.

## 2026-11-21 (session 7)
- mmu + tb: ALL TESTS PASSED (59 checks M1-M12). Fixes this session:
  - TB base map was missing 2 PTEs vs tools/mmu_addr.py output:
    0x000087FC (B_root_hi, M5 4M new-set) and 0x00020020 (C_l0[8], M7/M10
    VA 0x8004). Verified by set-diff of tool output vs TB ram_set lines
    (python).
  - TB init loop: 32768 -> 65536 words (word 0x8008 = 0x20020 was X ->
    PA=xxxxx004 FAU=x on M7/M10).
  - Test-expectation fix: M7 "S load U=0 OK" expected lat7 but the L2 entry
    (set8, tag VA[31:17]=0, asid0) filled by the earlier "U load U=0 13"
    request survives (L1 was evicted by the G-page fill, L2 set8 untouched)
    -> correct behavior is an L2 hit, lat2. RTL verified correct via S_R
    fill probes (fe1/fe2/fl_ok) + REQ match-wire probes; probes stripped
    after green (kept rlog).
- LESSONS:
  - Always set-diff the tool-generated constant map vs the TB's copy; both
    0x87FC and 0x20020 were dropped when the map was first written by hand.
  - Hex literal width: 0x2001C is 32'h0002001C (8 digits), not 32'h00002001C.
  - When a "hit" is observed where none should exist, first check the second
    TLB level: L1 eviction does NOT evict L2 (separate sets).
- next: l1_i/l1_d + tb, then core, soc, firmware (tests/*.S + clang build),
  full suite, synth (yosys/nextpnr/ecppack + fmax), board (lpf/openocd/boot
  stub), README

## 2026-11-21 (session 6)
- mmu TB status: 53 pass / 6 fail (cyc=292). M1-M4, M6, M8, M9, M11, M12 all green
  (incl. M12 mid-walk sfence flush-after-fill). Fails: M5 "new set miss",
  M7 x3, M10 x2.
- Fixed this session:
  - TB RAM slave index bug: `ram[a[14:2]]` (13b index) silently wrapped word
    addresses >= 0x8000 (0xC000->idx 4096 etc.). Max word idx = 0x8008
    (map C L0 @0x20020) -> index [17:2], array 65536. Repro: /tmp/t_task.v.
  - TB mmu_req race: requests issued while prior DONE still high consumed the
    stale response (every later phase desynced). Fix: wait DONE low (negedge)
    before asserting REQ.
  - RTL: l1_pa12/l2_pa12/h_pa12 12b->20b (entry stores PA[31:12] per
    design.md sec.7). 4M hit PA = {pa12[19:10], VA[21:0]}. (M5 "4M hit PA"
    was failing: PA[31:22] truncated.)
  - RTL: sfence page flush compared WAY bits of entry idx: L1 i[1:0]->i[3:2],
    L2 i[4:0]->i[7:3] (set bits). M12 now passes.
  - tools/mmu_addr.py: +satp C asid=1 word (S_C1=0x8040000C), +B_root_hi PTE
    @0x87FC = 0x008000CF (VA 0x7FFFFFFF 4M region), +4M 0x7FFFFFFF check.
- Remaining 6 fails + evidence (per-req DBG + TLB dump live in TB):
  - M5 "4M new set miss": DUT reads 0x87FC (rlog) -> 0 -> fault 12. TB base
    map LACKS ram_set(0x87FC, 0x008000CF) (earlier edit: wrong addr 0x807C +
    failed on 2 matches). Known fix: add the tool's line to the base map.
  - M7 x3 (U load U=0 / v=0 unmapped / S load U=0): PA=xxxxx004 FAU=x
    (X-propagation). Suspect: TB init loop zeroes only words 0..32767 of the
    65536 array (map C L0 idx 9 @0x20024 -> word 0x8009 = X). Fix: init all
    65536.
  - M10 x2 (C asid1 NG fill / NG flushed asid): same X-PA pattern; likely same
    root cause. Re-verify after the two fixes.
- OPEN RTL suspicion (unverified): reset zeroes only l1_v/l2_v; l1_st/l2_st/
  l1_pa12/... left X. fw1/fw2 min-stamp scan over X l1_st -> X way -> fill
  index X (l1_v[fe1] with fe1=X). Next probe: dump lru/l1_st[0..3]/fe1/fw1
  at fill (hierarchical or RTL DBG) — do NOT hand-reason iverilog X-index NBA
  write semantics.
- On green: remove TB instrumentation (tlb_dump task, per-req DBG, dn,
  DBG lines), keep rlog; mark mmu done in design.md sec.12.
- LESSONS:
  - iverilog -g2005: part-select index width silently wraps (13b index on a
    32768-word array for addrs needing 16b) — NO warning, silent corruption.
    Derive index width from the tool's max address, never eyeball.
  - iverilog -g2005: no `break` (elab error "unknown task") — use while.
  - TB protocol: never issue a request while prior DONE is high; gate on
    negedge for both edges.
  - sfence page flush must compare SET bits of {set,way}: L1 i[3:2],
    L2 i[7:3] (ways are not part of the page index).

## 2026-11-20 (session 5)
- plic + tb: ALL TESTS PASSED (24 checks P1-P13: reset, prio RW/reserved words,
  level-latch no-retraction, claim-needs-enable, per-ctx threshold
  (strict >), per-ctx enable, multicast first-claim-wins (shared IP),
  prio-desc/tie->low-ID, prio0=never, claim-ignores-threshold, gateway
  re-arm/complete (bad ID 0/17 ignored; no level = no re-pend), reserved
  offsets inert, SEL ignored (word only), ACK=1cyc, clean shutdown).
- rtl/plic.v: WB B4 slave, 16 level gateways, claim = max(prio desc, ID asc)
  among IP&en[c]&prio>0 (clears IP, returns ID, threshold-independent),
  complete re-arms gateway (ID not checked vs last claim), EIP[c]=|IP&en[c]
  &prio>thr[c]. Decode from tools/plic_addr.py (1M-word brute force).
- LESSONS:
  - Decode base-page: base 0x0C00_0000 has base[21:12]==0x000, NOT 0x0C0
    (the 0xC sits in bits 27-24). Off-by-0x0C0 decode made every access fall
    to reserved. Always take decode constants from the addr tool, never
    mental math.
  - iverilog -g2005: out-of-range part-select on a var (`en[16:1]` on
    `reg [15:0]`) silently X/no-ops, no error. en must be [16:0] (bit16=src16).
  - iverilog -g2005: Verilog FUNCTION called as a wire, with an `integer`
    loop index indexing reg arrays, mis-evaluated (claim always 0). Fixed:
    always @(*) with fixed-width (5-bit) loop index.
  - Convention: bit N = source N (enable val src1 = 2, srcs 1..5 = 0x3E).
  - TB: deasserted level does NOT re-pend after complete; TB must re-assert
    IRQ before expecting re-pend (P5).

## 2026-11-19 (session 4)
- wb_ic + tb: ALL TESTS PASSED (25 checks: reset, 1cyc/3cyc slave push->ack latency,
  cross-master order, decode routing, null slave, byte/SEL merge, 8-read burst
  pipelining, no-ACK slave + per-master STALL isolation, reset mid-flight + slave
  revive, 3cyc-slave parallelism, 450-op concurrent stress (3 LCG engines), exact
  region re-verify + ack/push balance, FIFO unit).
- rtl/wb_ic.v rewrite: combinational present-at-grant (slave STB+data at grant,
  FIFO pop tied to grant; empty-FIFO STB grants the pushed word directly: push@P,
  pop@P+1), combinational return (m_k_ACK = s_ACK & s_busy, same cycle as slave
  ACK). Latency per design.md sec.6: 1cyc slave STB@c -> m_ACK@c+1; same-master
  re-grant period off+2 (3 for 1cyc slave) -> 8-push burst total 24.
- tb_wb_slv: NOACK is now a runtime input (T9 revive); DELAY=1 now ACKs at c+1
  (sec.6: slave ACK >=1 cycle after STB; old same-cycle path violated protocol).
  Measured: 1cyc push->ack dt=3, 3cyc dt=4, burst=24 (tools/wb_ic_latency.py).
- tools/wb_ic_latency.py: cycle-accurate push->ack/burst/FIFO model; anchors are
  sec.6 latency + measured dt.
- iverilog gotcha: string labels via `task ok(input [255:0] s)` + %s print only
  32 chars; longer literals truncate (high end) SILENTLY. All TB labels <=32;
  guard comment at ok/err in all TBs. (Found: 4 PASS lines printed truncated.)
- notes/design.md sec.12: 16550/clint/wb_ic marked done.

## next (done in session 7)
- mmu finished: ALL TESTS PASSED (59). See session 7 entry above.

## 2026-11-18 (session 3)
- tools/addr.py (region/regmap modes). Caught: mtime regs at word 0x2FFE/0x2FFF (not 0x2FFF/0x3000).
  Verified decodes: CLINT ADR[31:16]==16'h0200, PLIC ADR[31:22]==10'h030, word idx ADR[15:2]/ADR[21:2].
- rtl/clint.v rewritten: lane b = byte b of register at byte addr ADR+b (word regs); per-register
  byte-merge fold (multi-lane writes to same word); 0x4004 overlap (read=mtc hi, write=both);
  mtime RO; reset cmp=all1 (no boot pending); +1/cyc.
- tb/tb_clint.v: ALL TESTS PASSED (36 checks: reset state, mtime +1/cyc deltas, msip/sstip/mtip
  edges, stc/mtc set->poll->sticky->clear, cmp0 both-pending, overlap, RO mtime, aligned+unaligned
  LW/SW, byte lanes (data in lane b pos), ACK timing, OOB no-ACK).
- NEW iverilog -g2005 gotcha: UNSIZED hex literal (0x...) as arg to task-with-output-port call
  -> "Syntax error in task arguments". Always use sized (32'h...).

## next
- wb_ic + tb (me), then mmu/tlb, l1_i/l1_d, core, soc, firmware, synth, board

## 2026-11-18 (session 2)
- u16550 (rtl/16550.v) + tb (tb/tb_16550.v): ALL TESTS PASSED (16 checks).
  Bugs found/fixed via TB: ADR[5:3]->ADR[2:0] decode; genvar in proc block;
  variable part-select chain (iverilog); 1-pop-per-R0-read semantics;
  tx start tick-align; LSR bit order (bit0 DR,1 OE,3 FE,5 TEMT,6 THRE + DR bit);
  TB: task `input` default 1-bit width trap (wait_ticks); 120ns bit period;
  decoder must sample once per tick (tick_ff); badstop must return line high.

## 2026-11-17 (session 1)
- Rules reiterated (AGENTS.md).
- Recon done: toolchain (yosys 0.70, iverilog 12, clang 18 w/ riscv32-unknown-elf target,
  nextpnr-ecp5, ecppack, openocd). No riscv-tests available; tests hand-written .S
  (user decision). No webfetch (user directive).
- Board: Colorlight 5a-75b v8.2 (LFE5U-25F BG256, 25MHz P6, SDRAM M12L64322A 2Mx32,
  SPI flash W25Q32J, no UART header — 16550 exposed on pins; LED T6, key R7,
  JTAG J27/J31/J32/J30). lpf base: ~/dev/project/chubby75/5a-75b/lpf/cl-5a-75v-v80.lpf
  (has SDRAM/flash/phy pins; needs JTAG/clock/LED additions -> lpf/).
- wb_sdram_ctrl (local, ~/dev/project/wb_sdram_ctrl) reusable for board DRAM.
- Read PLIC spec (v1.0.0 ratified) fully: NO U context (M/S only), register map
  +0x1000 pending, +0x2000 enables (ctx stride 0x80), +0x200000 threshold,
  +0x200004 claim/complete (ctx stride 0x1000); prio 0=never; ties->low ID;
  claim unaffected by threshold; complete re-arms level gateways.
- WB B4: classic STB/ACK/ERR/RTY/CYC + pipeline STALL + LOCK; registered-feedback
  (pipelined) mode per ch.4/5. Our interconnect: per-master in-order queues,
  1 outstanding per master, 3 pipeline stages (decode/slave-queue/return).
- Wrote notes/design.md (full architecture, memory map, protocols, test plan).

## next
- rtl/16550.v + tb, rtl/clint.v + tb, rtl/plic.v + tb  (THIS TURN if possible)

## 2026-12-12 (session 33) - design-level sanity: duplicate state + mip wiring
- Re-read notes (review/progress) to sync. HEAD 17cd96e, tree clean.
- CLK_HZ 20-vs-25 thread CLOSED: parametric CLK_FREQ safe; vh @25 TB-only; no bug.
- soc.v: single core/MMU, no duplicate instances; WB m0/m1/m2; clint_ip->PLIC only.
- F22 FOUND (design): hart mip lacks MTIP/STIP; timers only via PLIC src6/7->SEIP/MEIP.
  Spec priv 5114/5152 require read-only STIP/MTIP in mip reflecting compares.
  mie MTIE/STIE dead. emu mirrors (pins). Fix needs core ports + emu timer bits.
- F23 FOUND (design): CSR stimecmp (0x14D) independent dead state vs clint MMIO
  stimecmp; Sstc says same register. Two sources of truth. Untested (TB/emu dead).
- F24 (minor): misa lacks S/U though S/U modes implemented.
- design.md sec.7 trap causes CORRECTED (12/13/15 pf, 2 illegal, 4/6 misaligned).
- No RTL changes this session (findings pending user decision on fix options).

## 2026-12-12 (session 33b) - F22/F23/F24 IMPLEMENTED ("Fix all")
- F22: core.v +mtip/+stip ports; mip_r |= mtip<<7|stip<<5 (read-only).
  soc.v: clint ip_mtmr(clint_ip[3])->mtip, ip_stmr(clint_ip[2])->stip.
  tb_core/tb_c8 tie 0 (no clint in core-only TBs). PLIC src 6/7 kept.
  Neutral: no test enables STIE/MTIE (t03 mie=0xA00; t04/t05/t07 mie=0).
- F23 (option b): core CSR 0x14D/0x15D removed (read/write/reset); accesses trap
  illegal. stimecmp = CLINT MMIO only; hart sees compare via stip->mip.STIP RO
  (priv 5154). emu32: P['stimecmp'] + both case lines removed.
- F24: MISA_VAL 0x40141100 (tools/misa.py I M S U verified) in core.v; emu 0x301;
  tb_core.v C5-misa literal; tb_core.S comment. exp[17] regenerated via make.
- emu mip_now() unchanged (pins-only, core-only TBs tie mtip/stip 0): no desync.
- make regress 19/19 GREEN (core 54 checks); make synth clean (pre-existing warnings).
- notes updated: review.md F22-F24 marked FIXED; design.md sec.4 overlap text
  cleaned (was self-contradictory draft) + mip/misa notes; core.md misa lines.
