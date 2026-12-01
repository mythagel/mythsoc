#!/usr/bin/env python3
"""mmu_set_patch -- parameterize TLB SET counts (L1S default 4, L2S default 32).

Board synth variant shrinks sets to fit the LFE5U-25K LUT budget: the hit
lookup is a set-indexed mux tree, so depth = S2:S1 read fan-in per payload
bit. Sets become parameters L1S/L2S (powers of two, 2<=L1S<=4, 4<=L2S<=32);
SB1/SB2 = $clog2. All set/tag WIDTHS and PART-SELECTS derive from SB*, so
the default geometry (4/32) reproduces the current bitstreams EXACTLY:
  lk1s0=VA[13:12] lk1s1=VA[21:20] lk2s0=VA[16:12] lk2s1={2'b0,VA[22:20]}
  l1_tag=VA[31:14](18b)  l2_tag=VA[31:17](15b)  4M compare tag[9:0]
Correctness for S<default: entry key = {tag=VA[31:12+SB], set=VA[11+SB:12]};
4M set/compare use VA[21 -: SB] / {pad,VA[22:20]} -- a 4M entry whose fill-
time don't-care set bits differ from the lookup's just MISSES (walk+refill),
never aliasing (compare still demands tag[9:0]==VA[31:22]). sfence class 11
predicates re-split over the new {set,tag} fields; 4M stays set-agnostic.
"""
import sys
from pathlib import Path

src = Path(sys.argv[1]).read_text()

def sub1(old, new, label):
    global src
    assert src.count(old) == 1, f"{label}: count={src.count(old)}"
    src = src.replace(old, new)
    print("ok:", label)

# ---- 1. params
sub1("""    // TLB geometry: sets FIXED (L1 4, L2 32); ways parameterized (power of
    // two >= 2; index layout {set, way}). Defaults = design.md sec.7 sim
    // geometry (16 + 256 entries). Board variant 2/2 (notes/synth.md).
    parameter integer L1W = 4,
    parameter integer L2W = 8,
    parameter integer WB1 = $clog2(L1W),
    parameter integer WB2 = $clog2(L2W),
    parameter integer E1  = 4 * L1W,
    parameter integer E2  = 32 * L2W""",
"""    // TLB geometry: sets and ways parameterized (powers of two; index
    // layout {set, way}). Defaults = design.md sec.7 sim geometry
    // (L1 4s x 4w, L2 32s x 8w); synth variant 2s/8s x 2w. Set counts
    // derive SB1/SB2; all set/tag selects below are SB-derived so the
    // default geometry is bit-identical to the fixed-sets original.
    parameter integer L1S = 4,
    parameter integer L2S = 32,
    parameter integer L1W = 4,
    parameter integer L2W = 8,
    parameter integer SB1 = $clog2(L1S),
    parameter integer SB2 = $clog2(L2S),
    parameter integer WB1 = $clog2(L1W),
    parameter integer WB2 = $clog2(L2W),
    parameter integer E1  = L1S * L1W,
    parameter integer E2  = L2S * L2W""",
"params")

# ---- 2. tag array widths
sub1("    reg  [17:0] l1_tag [0:E1-1];",
     "    reg  [19-SB1:0] l1_tag [0:E1-1];", "l1_tag decl")
sub1("    reg  [14:0] l2_tag [0:E2-1];",
     "    reg  [19-SB2:0] l2_tag [0:E2-1];", "l2_tag decl")

# ---- 3. lookup set/tag wires
sub1("""    wire [1:0]  lk1s0 = VA_I[13:12];
    wire [1:0]  lk1s1 = VA_I[21:20];
    wire [4:0]  lk2s0 = VA_I[16:12];
    wire [4:0]  lk2s1 = {2'b00, VA_I[22:20]};
    wire [17:0] lk1t0 = VA_I[31:14];
    wire [9:0]  lk1t1 = VA_I[31:22];
    wire [14:0] lk2t0 = VA_I[31:17];
    wire [9:0]  lk2t1 = VA_I[31:22];""",
"""    wire [SB1-1:0] lk1s0 = VA_I[11+SB1 -: SB1];   // dflt VA[13:12]
    wire [SB1-1:0] lk1s1 = VA_I[21   -: SB1];     // dflt VA[21:20]
    wire [SB2-1:0] lk2s0 = VA_I[11+SB2 -: SB2];   // dflt VA[16:12]
    wire [SB2-1:0] lk2s1 = (SB2 > 3) ? { {(SB2-3){1'b0}}, VA_I[22:20] }
                                     : VA_I[21 -: SB2];  // dflt {2'b0,VA[22:20]}
    wire [19-SB1:0] lk1t0 = VA_I[31 -: 20-SB1];   // dflt VA[31:14]
    wire [9:0]  lk1t1 = VA_I[31:22];
    wire [19-SB2:0] lk2t0 = VA_I[31 -: 20-SB2];   // dflt VA[31:17]
    wire [9:0]  lk2t1 = VA_I[31:22];""",
"lookup wires")

# ---- 4. ix widths
sub1("""    reg [1+WB1:0] ix1a, ix1b;
    reg [4+WB2:0] ix2a, ix2b;""",
"""    reg [SB1+WB1-1:0] ix1a, ix1b;
    reg [SB2+WB2-1:0] ix2a, ix2b;""",
"ix widths")

# ---- 5. fill idx set/tag sources
sub1("""    wire [1:0]  f1s = frm_eff ? va_r[21:20] : va_r[13:12];
    wire [4:0]  f2s = frm_eff ? {2'b00, va_r[22:20]} : va_r[16:12];
    wire [17:0] f1t = frm_eff ? {8'b0, va_r[31:22]} : va_r[31:14];
    wire [14:0] f2t = frm_eff ? {5'b0, va_r[31:22]} : va_r[31:17];""",
"""    wire [SB1-1:0] f1s = frm_eff ? va_r[21   -: SB1] : va_r[11+SB1 -: SB1];
    wire [SB2-1:0] f2s = frm_eff ? ((SB2 > 3) ? { {(SB2-3){1'b0}}, va_r[22:20] }
                                              : va_r[21 -: SB2])
                                 : va_r[11+SB2 -: SB2];
    wire [19-SB1:0] f1t = frm_eff ? { {(10-SB1){1'b0}}, va_r[31:22] }
                                  : va_r[31 -: 20-SB1];
    wire [19-SB2:0] f2t = frm_eff ? { {(10-SB2){1'b0}}, va_r[31:22] }
                                  : va_r[31 -: 20-SB2];""",
"fill idx")

# ---- 6. fe widths
sub1("""    wire [1+WB1:0] fe1 = {f1s, fw1};
    wire [4+WB2:0] fe2 = {f2s, fw2};""",
"""    wire [SB1+WB1-1:0] fe1 = {f1s, fw1};
    wire [SB2+WB2-1:0] fe2 = {f2s, fw2};""",
"fe widths")

# ---- 7. sfence class-11 4K predicates (sfa + sfb, L1 + L2)
sub1("i / L1W == sfa_va[13:12] &&",
     "i / L1W == sfa_va[11+SB1 -: SB1] &&", "sf a l1 set")
sub1("l1_tag[i] == sfa_va[31:14]) ||",
     "l1_tag[i] == sfa_va[31 -: 20-SB1]) ||", "sf a l1 tag")
sub1("i / L1W == sfb_va[13:12] &&",
     "i / L1W == sfb_va[11+SB1 -: SB1] &&", "sf b l1 set")
sub1("l1_tag[i] == sfb_va[31:14]) ||",
     "l1_tag[i] == sfb_va[31 -: 20-SB1]) ||", "sf b l1 tag")
sub1("i / L2W == sfa_va[16:12] &&",
     "i / L2W == sfa_va[11+SB2 -: SB2] &&", "sf a l2 set")
sub1("l2_tag[i] == sfa_va[31:17]) ||",
     "l2_tag[i] == sfa_va[31 -: 20-SB2]) ||", "sf a l2 tag")
sub1("i / L2W == sfb_va[16:12] &&",
     "i / L2W == sfb_va[11+SB2 -: SB2] &&", "sf b l2 set")
sub1("l2_tag[i] == sfb_va[31:17]) ||",
     "l2_tag[i] == sfb_va[31 -: 20-SB2]) ||", "sf b l2 tag")

# ---- 8. header geometry comment
sub1("""//   L1 16e = 4 sets x 4 ways:  4K: set VA[13:12] tag VA[31:14]
//                              4M: set VA[21:20] tag VA[31:22]
//   L2 256e = 32 sets x 8 ways: 4K: set VA[16:12] tag VA[31:17]
//                              4M: set VA[22:20] tag VA[31:22]""",
"""//   L1 16e = L1S sets x L1W ways (dflt 4x4): 4K: set VA[11+SB1:12]
//          tag VA[31:12+SB1]; 4M: set VA[21:20] tag VA[31:22] (tag[9:0])
//   L2 256e = L2S sets x L2W ways (dflt 32x8): 4K: set VA[11+SB2:12]
//          tag VA[31:12+SB2]; 4M: set {pad,VA[22:20]} tag VA[31:22]
//   (default geometry: the exact bit layouts of the fixed-sets original)""",
"header comment")

Path(sys.argv[2]).write_text(src)
print("patched ->", sys.argv[2])
