// l1_d -- direct-mapped L1 data cache (mythrv32)
//
// 32-byte lines: LINES x 8 words x 32b (default 128 lines = 4 KiB).
// Index PA[LB+4:5], line word select PA[4:2], tag PA[31:LB+5],
// LB=$clog2(LINES). LINES shrinkable for synthesis (board variant
// preserves byte size via CACHE_LINES_D), same rationale as l1_i.v.
// Write-through; STORE miss writes memory directly (line NOT filled); store
// hit writes the line word + writes through. LOAD miss fetches the FULL
// 32B line -- 8 sequential WB reads (B4 has no bursts), then FILLS -- but
// only for the cacheable window (design.md sec.2: DRAM PA[31:22]==10'h200,
// plus ROM PA[31:22]==10'h000 -- immutable).
// DEVICE PAs (PLIC/CLINT/UART) are strict pass-through: no hit ever,
// no fill -- device reads have side effects (PLIC claim, UART R0 pop) and
// must never see stale line data (tb_soc p2 storm, session 17).
// WB B4 master (SoC master m1, read/write): 1 STB pulse per transfer,
// {WE,ADR,DAT} valid on the STB cycle, waits ACK_I (any latency >= 1),
// 1 outstanding. No STALL/ERR/CYC (wb_ic sec.6 protocol).
//
// Request interface (from MA; 1 outstanding, 1-ahead on DONE):
//   REQ_I is a 1-cycle pulse, asserted while idle (DONE_O low) OR
//   during the previous transfer's DONE cycle (hit or miss; DATA_O is
//   a held register, sampled the DONE cycle).
//   WEN_I: 0=load, 1=store; WDAT_I/SEL_I valid on REQ for stores
//   (SEL_I byte lanes pass to the WB write and select the merge lanes
//   of the line word; loads/fills stay 4'b1111). PA_I[1:0] may be
//   nonzero (sub-word access; MA extracts/replicates lanes itself) --
//   the line word is PA_I[4:2].
//   load hit  : DONE_O 1 cycle after REQ (latency 1); DATA_O = line word.
//   load miss : cacheable: 8-beat line fill, DONE on the last beat
//               (1-cyc slave: latency 3 + 2*7 = 17 from REQ); requested
//               word captured from its beat; DATA_O valid at DONE.
//   device load miss: single WB read (1-cyc slave: latency 3); no fill.
//   store (hit or miss): single WB write, DONE 1 cycle after memory ACK
//               (1-cyc slave: latency 3 from REQ).
// Reset: v[]=0; tag/mem left X (dead lines: v=0 gates the tag compare).

`default_nettype none

module l1_d #(
    parameter integer LINES = 128,          // 128 x 32B = 4 KiB
    parameter integer LB    = $clog2(LINES)
) (
    input clk, rst,
    input        REQ_I,
    input [3:0]  SEL_I,
    input [31:0] PA_I,
    input        WEN_I,
    input [31:0] WDAT_I,
    output reg   DONE_O,
    output reg [31:0] DATA_O,
    // WB B4 master (read/write)
    output       STB_O,
    output [3:0] SEL_O,
    output [31:0] ADR_O,
    output       WE_O,
    output [31:0] WDAT_O,
    input        ACK_I,
    input [31:0] DAT_I
);

    localparam W_IDLE = 3'd0, W_W1S = 3'd1, W_W1W = 3'd2;
    localparam [2:0] LASTW = 3'd7;          // 8 words per 32B line
    localparam [9:0] DRAM_REG = 10'h200;    // PA[31:22] of DRAM (design.md sec.2)
    reg [2:0] st;

    reg             v   [0:LINES-1];
    reg [27-LB-1:0] tag [0:LINES-1];        // PA[31:LB+5]
    reg [255:0]     mem [0:LINES-1];        // 32B lines

    reg [31:0] adr_r, wd_r;
    reg [3:0]  sel_r;
    reg        wen_r, fill_r;
    reg [2:0]  wc;                          // fill beat / word-in-line

    wire [LB-1:0] idx  = PA_I[LB+4:5];
    wire [LB-1:0] fidx = adr_r[LB+4:5];     // line being refilled
    // cacheable: DRAM (0x8000_0000) or ROM (0x0000_0000, immutable).
    // Devices (CLINT/PLIC/UART) must NEVER fill/hit: reads have side effects.
    wire        cacheable = (PA_I[31:22] == 10'h200) || (PA_I[31:22] == 10'h000);
    wire        hit = cacheable && v[idx] && (tag[idx] == PA_I[31:LB+5]);

    assign STB_O = !rst && (st == W_W1S);   // !rst: sync-reset conversion
                                            // (no STB while held in reset --
                                            // mirrors l1_i I8 rationale)
    assign SEL_O = (st == W_W1S) && wen_r ? sel_r : 4'b1111;
    assign WE_O  = (st == W_W1S) && wen_r;
    // fill beats walk the aligned line base; other transfers pass PA_I
    // through unmodified (device byte stores keep PA_I[1:0] for the slave)
    assign ADR_O  = fill_r ? {adr_r[31:5], wc, 2'b00} : adr_r;
    assign WDAT_O = wd_r;

    // SYNCHRONOUS reset: drives the v/tag/mem arrays (async-reset writer
    // process => yosys register-list fallback, no $mem). Same reset-window
    // parity argument as l1_i.v.
    integer i, j;
    always @(posedge clk) begin
        if (rst) begin
            st <= W_IDLE;
            DONE_O <= 1'b0;
            adr_r <= 32'h0;
            wd_r <= 32'h0;
            sel_r <= 4'h0;
            wen_r <= 1'b0;
            fill_r <= 1'b0;
            wc <= 3'd0;
            for (i = 0; i < LINES; i = i + 1)
                v[i] <= 1'b0;
        end else begin
            DONE_O <= 1'b0;
            case (st)
            W_IDLE: begin
                if (REQ_I) begin
                    adr_r <= PA_I;
                    wen_r <= WEN_I;
                    wd_r  <= WDAT_I;
                    sel_r <= SEL_I;
                    if (WEN_I) begin
                        // store: byte-merge line word if present (hit),
                        // single WB write-through
                        fill_r <= 1'b0;
                        if (hit) begin
                            for (j = 0; j < 4; j = j + 1)
                                if (SEL_I[j])
                                    mem[idx][PA_I[4:2]*32 + j*8 +: 8]
                                        <= WDAT_I[j*8 +: 8];
                        end
                        st <= W_W1S;
                    end else if (hit) begin
                        // load hit: serve line word PA_I[4:2]
                        DATA_O <= mem[idx][PA_I[4:2]*32 +: 32];
                        DONE_O <= 1'b1;
                    end else begin
                        // load miss: WB read; cacheable fills the whole line
                        fill_r <= cacheable;
                        wc <= 3'd0;
                        st <= W_W1S;
                    end
                end
            end
            W_W1S: st <= W_W1W;
            W_W1W: if (ACK_I) begin
                if (fill_r && wc != LASTW) begin
                    // intermediate fill beat: store word, capture the
                    // requested word when its beat arrives
                    mem[fidx][wc*32 +: 32] <= DAT_I;
                    if (wc == adr_r[4:2])
                        DATA_O <= DAT_I;
                    wc <= wc + 3'd1;
                    st <= W_W1S;
                end else begin
                    if (!wen_r) begin
                        if (fill_r) begin
                            // last fill beat: store word, mark line valid
                            mem[fidx][wc*32 +: 32] <= DAT_I;
                            if (wc == adr_r[4:2])
                                DATA_O <= DAT_I;
                            v[fidx]    <= 1'b1;
                            tag[fidx]  <= adr_r[31:LB+5];
                        end else begin
                            // device pass-through read
                            DATA_O <= DAT_I;
                        end
                    end
                    DONE_O <= 1'b1;
                    st <= W_IDLE;  // DONE cycle accepts 1-ahead REQ (hit or miss)
                end
            end
            default: ;
            endcase
        end
    end

endmodule
`default_nettype wire
