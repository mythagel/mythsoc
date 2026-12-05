# 16550 UART fix session notes

Goal: rtl/16550.v was a "simplified-but-documented" model (notes/review.md)
whose register map/semantics deviate from NS16550A. Re-do it against the
reference: ~/dev/project/uart16550 (opencores UART16550, Jacob Gorban spec
rev 0.6 = source of truth, extracted to /tmp/opencode/uart_spec.txt).

## Spec facts used (UART_spec.pdf + rtl/verilog/*)
- Map: 0 RBR/THR/DLL, 1 IER/DLM, 2 IIR/FCR, 3 LCR, 4 MCR(W), 5 LSR(R),
  6 MSR(R), 7 SCR. DLAB=LCR[7] reroutes 0/1 to divisor latch (16-bit,
  DL = clk/(16*baud); counter starts on DLL write; write MSB first).
- IER [3:0] = RDA, THRE, RLS, MSI.
- IIR = {4'b1100, code}: none=1, RLS=6, RDA=4, THRE=2, TI(C)=C, MS=0.
  Reset C1h. Pending flags with rise-latch + per-source clear conditions
  (uart_regs.v:797-853) drive INT_O level.
- FCR: bit0 ignored, bit1=RX fifo reset, bit2=TX fifo reset, [7:6]=trigger
  1/4/8/14. Reset C0h (i.e. trigger 14!). FW must set trigger before
  relying on RDA irq.
- LSR bits: DR,OE,PE,FE,BI,THRE(5),TEMT(6),error-in-fifo(7). 1..4,7 clear
  on LSR read (lsr_mask); 5,6 clear on THR write, set via edge+block logic
  (THRE re-set delayed ~1 char time after write, uart_regs.v:715-742).
- MSR: delta bits [3:0] on change of (loopback-aware) {dcd,ri,dsr,cts},
  cleared on MSR read; [7:4]=complements (loopback: OUT2/OUT1/DTR/RTS).
  This core: no modem pads -> inputs tied inactive(1) -> idle MSR=F0h.
- RX: 2-FF sync; x16 enables, start confirm at mid-start-bit, all samples
  at bit center; 5-8 data bits, odd/even/stick parity, break detection
  (>=1 char low -> zero byte w/ BI + FE entry); RFIFO 16 deep with
  per-entry {BI,PE,FE} flags; overrun when full+push.
- TX: TFIFO 16 + shift reg, parity/stop generation, LCR.BC forces 0.
- Loopback (MCR[4]): tx->rx internal, pad stays 1.
- Deviations from reference (documented in rtl header):
  * DL reset = round(CLK_FREQ/(16*BAUD)) from params (ref: 0 = dead until
    programmed) so pre-driver board code still emits.
  * MSR delta compares the loopback-effective signals (ref compares pads
    only -> no MSI delta in loopback; real 16550 loops them).
  * rx_reset also clears rda/ti pending (ref could leave INT stuck high
    after FCR reset with count dropped below trigger, no fifo_read).
  * RBR read when empty returns 0 (ref: stale RAM content).
  * FCR trigger in reference RTL = FCR[7:6] (spec 4.4; NOT the 16550A
    datasheet's [5:4]). We follow the reference.

## Bus interface kept (project wb_ic protocol, session-17 lesson)
- Aligned window decode grp4=ADR[2]; per-SEL-lane gating of every write
  AND of every side-effecting read (pop/lsr/msr/iir); DAT_O+ACK 1 cycle
  after STB.

## Consumers to update (map/bit changes)
- tb/tb_16550.v: rewrite (bit time = 16 cycles with tb params 100/20).
- tb/tb_soc.v, tb_soc_fw.S: send_rx 16-cycle bits; FCR=0x03 setup before
  IER=1 (trig 1); hier refs dut.s2uart.ier[0] still valid.
- tests/t05_soc.c: E5 scan values (LSR@5 etc), DLAB test, E6 THRE/TEMT
  bits 5/6, E6b trigger semantics (1/4/8/14), FCR reset bit 1.
- tests/t03_intr.c: add FCR trig=1 write; IER bit0 same.
- tests/board_stub.c, board_demo.c: U_LSR 0x7 -> 0x5.
- notes/design.md sec.5 rewrite.

## Status
- [x] spec extracted + reference RTL read (uart_regs/receiver/transmitter/
      rfifo/tfifo/sync_flops/defines)
- [x] DL sanity via python (20MHz->11 @115200, -1.36%)
- [x] rtl/16550.v rewrite (tb_16550: 84 checks PASS)
- [x] tb_16550 rewrite + pass
- [x] fw/tb consumer updates: tb_soc.v, tb_soc_fw.S, t03, t05, board_stub/
      board_demo (t05 ALL PASS, board_sim ALL PASS)
- [x] t03 fixed (see below) -- regress rerun in progress
- [ ] notes/design.md sec.5 rewrite + progress.md entry

## t03 fallout + root cause (session 31)
Adding wr8(UART_FCR,0x03) to main shifted code layout +8B and exposed a
FRAGILE TEST TIMING assumption in s_phase: the P9 M-timer arm used
mtimecmp = mtime+30, but the lead is consumed by the arm path itself --
mtime read -> 4 WB stores through ma_wait (~6 cyc each) puts the MTC_LO
write retire at ~t+22..t+30: ip_mtmr rises WHILE the s_phase tail
(lw ra/addi sp/j s_wait3) is still retiring. int_fire is legal on any
clean NON-BRANCH retire, so it wins on addi@0x1190 -> mepc = the `j`
itself -> chk49 window [s_wait3,+0x18) fails. RTL correct (spec: defer
to next retire); fixed by raising the lead to t+120 (s_wait3 never
terminates by itself -> trap lands deep in the spin, deterministic).
NB the +0x18 window is layout-robust: s_wait3 self-closes (lui/lui/addi/
lw/bne/ret), no pool out of it.

## Forensic trap: stale ROM hex (session 31)
tb_fw.vcd analysis decoded a STALE tb/t_fw_t03.hex run with the CURRENT
elf map: s_shim region appeared "shifted -2 words" (line-content
corruption was a mirage -- old image vs new disasm). ALWAYS regenerate
hex+elf+sync-check before VCD forensics:
  touch build/c/t0X.bin && make tb/t_fw_t0X.hex && make t0X
(compare tools: bin2hex output vs llvm-objcopy -O binary word-by-word).

