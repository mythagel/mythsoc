// l1_i -- direct-mapped L1 instruction cache (mythrv32)
//
// 32-byte lines: LINES x 8 words x 32b (default 128 lines = 4 KiB).
// Index PA[LB+4:5], line word select PA[4:2], tag PA[31:LB+5],
// LB=$clog2(LINES). LINES is shrinkable for synthesis (board variant
// preserves byte size via CACHE_LINES_I; 256 B = 8 lines; async tag/v
// compare keeps the arrays FF-mapped, so size buys FFs back -- see
// notes/synth.md).
// WB B4 read-only master (SoC master m0): 1 STB pulse per transfer,
// ADR valid on the STB cycle, waits ACK_I (any latency >= 1), 1
// outstanding. No STALL/ERR/CYC (wb_ic sec.6 protocol).
//
// Request interface (from IF; 1 outstanding, 1-ahead on DONE):
//   REQ_I is a 1-cycle pulse, asserted while idle (DONE_O low, no
//   transfer in flight) OR during the previous transfer's DONE cycle
//   (hit or miss; DATA_O is a held register, sampled the DONE cycle).
//   PA_I is the fetch address: word-aligned (RV32I fetch).
//   hit   : DONE_O 1 cycle after REQ (latency 1); DATA_O = line word.
//   miss  : FULL line fill -- 8 sequential WB reads (B4 has no bursts);
//           DONE_O 1 cycle after the last beat's ACK
//           (1-cyc slave: latency 3 + 2*7 = 17 from REQ). The requested
//           word is captured on its own beat; DATA_O valid at DONE.
//   INVAL : clears all lines (fence.i / mret / sret), 1 cycle, no DONE.
// Reset: v[]=0; tag/mem left X (dead lines: v=0 gates the tag compare).

`default_nettype none

module l1_i #(
    parameter integer LINES = 128,          // 128 x 32B = 4 KiB
    parameter integer LB    = $clog2(LINES)
) (
    input clk, rst,
    input        REQ_I,
    input [31:0] PA_I,
    input        INVAL_I,
    output reg   DONE_O,
    output reg [31:0] DATA_O,
    // WB B4 master (read-only)
    output       STB_O,
    output [3:0] SEL_O,
    output [31:0] ADR_O,
    output       WE_O,
    input        ACK_I,
    input [31:0] DAT_I
);

    localparam W_IDLE = 3'd0, W_W1S = 3'd1, W_W1W = 3'd2;
    localparam [2:0] LASTW = 3'd7;          // 8 words per 32B line
    reg [1:0] st;

    reg             v   [0:LINES-1];
    reg [27-LB-1:0] tag [0:LINES-1];        // PA[31:LB+5]
    reg [255:0]     mem [0:LINES-1];        // 32B lines

    reg [31:0] adr_r;
    reg [2:0]  wc;                          // fill beat / word-in-line

    wire [LB-1:0] idx  = PA_I[LB+4:5];
    wire [LB-1:0] fidx = adr_r[LB+4:5];     // line being refilled
    wire          hit = v[idx] && (tag[idx] == PA_I[31:LB+5]);

    assign STB_O = !rst && (st == W_W1S);   // !rst: sync-reset conversion
                                            // (a held-reset cache must not
                                            // present STB mid-miss -- I8)
    assign SEL_O = 4'b1111;
    assign WE_O  = 1'b0;
    assign ADR_O = {adr_r[31:5], wc, 2'b00};   // walks the aligned line

    // SYNCHRONOUS reset: this process drives the storage arrays v/tag/mem.
    // An async-reset writer process makes yosys replace each array with a
    // register list (frontend fallback, no $mem); clk-only + sync clear
    // infers $mem (memory_map -> FF here BY DESIGN: the hit path uses the
    // async read ports, see header). Reset-window parity: TBs/board hold
    // rst across >=2 rising edges; v[] is cold before any REQ.
    integer i;
    always @(posedge clk) begin
        if (rst) begin
            st <= W_IDLE;
            DONE_O <= 1'b0;
            adr_r <= 32'h0;
            wc <= 3'd0;
            for (i = 0; i < LINES; i = i + 1)
                v[i] <= 1'b0;
        end else begin
            DONE_O <= 1'b0;
            case (st)
            W_IDLE: begin
                if (REQ_I) begin
                    if (hit) begin
                        DATA_O <= mem[idx][PA_I[4:2]*32 +: 32];
                        DONE_O <= 1'b1;
                    end else begin
                        adr_r <= PA_I;
                        wc <= 3'd0;
                        st <= W_W1S;
                    end
                end else if (INVAL_I) begin
                    for (i = 0; i < LINES; i = i + 1)
                        v[i] <= 1'b0;
                end
            end
            W_W1S: st <= W_W1W;
            W_W1W: if (ACK_I) begin
                mem[fidx][wc*32 +: 32] <= DAT_I;
                if (wc == adr_r[4:2])
                    DATA_O <= DAT_I;          // requested word
                if (wc == LASTW) begin
                    v[fidx]   <= 1'b1;
                    tag[fidx] <= adr_r[31:LB+5];
                    DONE_O <= 1'b1;
                    st <= W_IDLE;  // DONE cycle accepts 1-ahead REQ (hit or miss)
                end else begin
                    wc <= wc + 3'd1;
                    st <= W_W1S;
                end
            end
            default: ;
            endcase
        end
    end

endmodule
`default_nettype wire
