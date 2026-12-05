// u16550 -- NS16550A-compatible UART (FIFO-only mode), Wishbone B4 slave.
// (mythrv32)  Ported from the opencores UART16550 reference core
// (~/dev/project/uart16550, Jacob Gorban spec rev 0.6) with the project's
// aligned-window WB decode (session-17 lane-gating rules) and small
// documented deviations below.
//
// Registers at byte offset ADR[2:0] (LW/SW transfers the 4-register window
// {grp4*4+0..3}, grp4=ADR[2]; every write AND every side-effecting read is
// gated on the SEL lane of its register):
//   0  RBR (rd, pops RFIFO) / THR (wr, pushes TFIFO) / DLL  (DLAB=1)
//   1  IER [3:0]=RDA,THRE,RLS,MSI  / DLM (DLAB=1)
//   2  IIR (rd) / FCR (wr): bit0 ignored, bit1 RX-fifo reset, bit2
//      TX-fifo reset, [7:6] RX trigger 1/4/8/14 (reset C0h -> 14)
//   3  LCR: [1:0] length 5/6/7/8, [2] stop (1.5 if 5-bit), [3] PE,
//      [4] even, [5] stick, [6] break-control, [7] DLAB
//   4  MCR (wr): DTR,RTS,OUT1,OUT2,loopback; reads 0
//   5  LSR (rd): DR,OE,PE,FE,BI,THRE(5),TEMT(6),ERR-in-fifo(7);
//      bits 1..4,7 clear on read, 5,6 clear on THR write
//   6  MSR (rd): deltas [3:0] clear on read; idle F0h (no modem pads)
//   7  SCR (rw)
// IIR codes: 0xC1 none, C6 RLS, C4 RDA, CC timeout, C2 THRE, C0 modem.
// Baud: divisor latch DL, enable tick every DL cycles, x16 oversampling,
// bit sampled at centre (2-FF sync + start re-confirm, like the ref core).
// DL resets to round(CLK_FREQ/(16*BAUD)), min 1 -- DEVIATION: the ref
// resets DL=0 (serial I/O dead until programmed); the parameter default
// keeps pre-driver board code alive.  Software may reprogram via DLAB.
// Other deviations from the reference (notes/uart_fix.md):
//   * MSR delta bits track the LOOPBACK-EFFECTIVE modem signals (the ref
//     compares pads only, so MSR deltas could never fire in loopback).
//   * FCR RX reset also clears the RDA/TI pending flags (ref could leave
//     INT_O stuck after a reset dropped the count below the trigger).
//   * RBR read with an empty FIFO returns 0 (ref: stale RAM content).
//   * FCR trigger bits are FCR[7:6] per the reference spec 4.4 (NOT the
//     NS16550A datasheet's FCR[5:4]).
// WB B4: single cycle; DAT_O valid when ACK_O (one cycle after STB); no ERR.
`default_nettype none

module u16550 #(
    parameter CLK_FREQ = 25_000_000,
    parameter BAUD     = 115_200
)(
    input  clk, rst,
    // Wishbone B4 slave
    input        STB_I,
    input        WE_I,
    input  [3:0] SEL_I,
    input  [31:0] ADR_I,
    input  [31:0] DAT_I,
    output reg [31:0] DAT_O,
    output reg        ACK_O,
    // UART
    input  rxd,
    output txd,
    output irq
);

    localparam [15:0] DL_DEF = (CLK_FREQ + 8*BAUD) / (16*BAUD);
    localparam [15:0] DL_RST = DL_DEF == 0 ? 16'd1 : DL_DEF;

    // ------------------------------------------------------- wb decode
    wire grp4 = ADR_I[2];
    wire w_strb = STB_I & WE_I, r_strb = STB_I & ~WE_I;
    wire w_rbr = w_strb & ~grp4 & SEL_I[0];   // THR push / DLL
    wire w_ier = w_strb & ~grp4 & SEL_I[1];   // IER / DLM
    wire w_fcr = w_strb & ~grp4 & SEL_I[2];
    wire w_lcr = w_strb & ~grp4 & SEL_I[3];
    wire w_mcr = w_strb &  grp4 & SEL_I[0];
    wire w_scr = w_strb &  grp4 & SEL_I[3];
    wire r_rbr = r_strb & ~grp4 & SEL_I[0];
    wire r_iir = r_strb & ~grp4 & SEL_I[2];
    wire r_lsr = r_strb &  grp4 & SEL_I[1];
    wire r_msr = r_strb &  grp4 & SEL_I[2];
    wire [7:0] d0 = DAT_I[7:0],   d1 = DAT_I[15:8];
    wire [7:0] d2 = DAT_I[23:16], d3 = DAT_I[31:24];

    // ---------------------------------------------------------- regs
    reg [7:0] lcr, scr, dll, dlm;
    reg [3:0] ier, iir;
    reg [1:0] fcr;                    // FCR[7:6] trigger
    reg [4:0] mcr;
    wire dlab     = lcr[7];
    wire loopback = mcr[4];

    wire fifo_write = w_rbr & ~dlab;          // THR -> TFIFO
    wire fifo_read  = r_rbr & ~dlab;          // RBR pop

    reg rx_reset, tx_reset;                   // FCR write pulses (1 cycle)
    reg start_dlc;
    reg lsr_mask_d, lsr_read, msr_read, iir_read;

    // ------------------------------------------------------- baud gen
    wire [15:0] dll_dlm = {dlm, dll};
    reg [15:0] dlc;
    always @(posedge clk or posedge rst) begin
        if (rst)                        dlc <= 16'd0;
        else if (start_dlc | ~|dlc)     dlc <= dll_dlm - 16'd1;  // preset
        else                            dlc <= dlc - 16'd1;
    end
    reg enable;                               // 1 cycle every DL clk = 16x baud
    always @(posedge clk or posedge rst)
        if (rst) enable <= 1'b0;
        else     enable <= (|dll_dlm) & ~(|dlc);

    // -------------------------------------------------------- rx sync
    reg rxd_1, rxd_2;
    always @(posedge clk or posedge rst) begin
        if (rst) begin rxd_1 <= 1'b1; rxd_2 <= 1'b1; end
        else     begin rxd_1 <= rxd;  rxd_2 <= rxd_1; end
    end

    // ---------------------------------------------------- rx datapath
    wire tx_line;                             // transmitter shift output
    wire rx_in = loopback ? tx_line : rxd_2;
    reg  [7:0] counter_b;                     // low-time (break) counter
    reg  [9:0] counter_t;                     // timeout counter
    wire       break_det = (counter_b == 8'd0);

    reg [9:0] toc_value;                      // 4 char times - 1 (enables)
    always @(lcr) case (lcr[3:0])
        4'b0000:   toc_value = 10'd447;       //  7 bits
        4'b0100:   toc_value = 10'd479;       //  7.5
        4'b0001,
        4'b1000:   toc_value = 10'd511;       //  8
        4'b1100:   toc_value = 10'd543;       //  8.5
        4'b0010,
        4'b0101,
        4'b1001:   toc_value = 10'd575;       //  9
        4'b0011,
        4'b0110,
        4'b1010,
        4'b1101:   toc_value = 10'd639;       // 10 (8N1)
        4'b0111,
        4'b1011,
        4'b1110:   toc_value = 10'd703;       // 11
        default:   toc_value = 10'd767;       // 4'b1111: 12
    endcase
    wire [7:0] brc_value = toc_value[9:2];    // 1 char time - 1

    localparam SR_IDLE=4'd0, SR_REC_START=4'd1, SR_REC_BIT=4'd2,
               SR_REC_PARITY=4'd3, SR_REC_STOP=4'd4, SR_CHECK_PARITY=4'd5,
               SR_REC_PREPARE=4'd6, SR_END_BIT=4'd7, SR_CA_LC_PARITY=4'd8,
               SR_WAIT1=4'd9, SR_PUSH=4'd10;
    reg [3:0]  rstate, rcounter16;
    reg [2:0]  rbit_counter;
    reg [7:0]  rshift;
    reg        rparity, rparity_error, rframing_error, rparity_xor;
    reg [10:0] rf_data_in;                    // {data, BI, PE, FE}
    reg        rf_push, rf_push_q;
    wire       rf_push_pulse = rf_push & ~rf_push_q;

    always @(posedge clk) begin
        if (rst) begin
            rstate <= SR_IDLE; rcounter16 <= 4'd0; rbit_counter <= 3'd0;
            rshift <= 8'd0; rparity <= 1'b0; rparity_error <= 1'b0;
            rframing_error <= 1'b0; rparity_xor <= 1'b0;
            rf_push <= 1'b0; rf_push_q <= 1'b0; rf_data_in <= 11'd0;
        end else begin
            rf_push_q <= rf_push;
            if (enable) begin
                case (rstate)
                SR_IDLE: begin
                    rf_push    <= 1'b0;
                    rf_data_in <= 11'd0;
                    rcounter16 <= 4'b1110;
                    if (rx_in == 1'b0 & ~break_det)   // start-bit pulse?
                        rstate <= SR_REC_START;
                end
                SR_REC_START: begin           // wait for mid-start-bit
                    rf_push <= 1'b0;
                    if (rcounter16 == 4'd7)
                        rstate <= rx_in ? SR_IDLE : SR_REC_PREPARE;
                    rcounter16 <= rcounter16 - 4'd1;
                end
                SR_REC_PREPARE: begin
                    case (lcr[1:0])
                    2'b00: rbit_counter <= 3'b100;
                    2'b01: rbit_counter <= 3'b101;
                    2'b10: rbit_counter <= 3'b110;
                    2'b11: rbit_counter <= 3'b111;
                    endcase
                    if (rcounter16 == 4'd0) begin
                        rstate <= SR_REC_BIT;
                        rshift <= 8'd0;
                    end
                    rcounter16 <= rcounter16 - 4'd1;   // 0 -> wraps to 15 (ref)
                end
                SR_REC_BIT: begin
                    if (rcounter16 == 4'd0) rstate <= SR_END_BIT;
                    if (rcounter16 == 4'd7)
                        case (lcr[1:0])
                        2'b00: rshift[4:0] <= {rx_in, rshift[4:1]};
                        2'b01: rshift[5:0] <= {rx_in, rshift[5:1]};
                        2'b10: rshift[6:0] <= {rx_in, rshift[6:1]};
                        2'b11: rshift[7:0] <= {rx_in, rshift[7:1]};
                        endcase
                    rcounter16 <= rcounter16 - 4'd1;
                end
                SR_END_BIT: begin
                    if (rbit_counter == 3'b0) begin
                        if (lcr[3]) rstate <= SR_REC_PARITY;
                        else begin
                            rstate <= SR_REC_STOP;
                            rparity_error <= 1'b0;    // no parity - no error
                        end
                    end else begin
                        rstate <= SR_REC_BIT;
                        rbit_counter <= rbit_counter - 3'd1;
                    end
                    rcounter16 <= 4'b1110;
                end
                SR_REC_PARITY: begin
                    if (rcounter16 == 4'd7) begin
                        rparity <= rx_in;
                        rstate  <= SR_CA_LC_PARITY;
                    end
                    rcounter16 <= rcounter16 - 4'd1;
                end
                SR_CA_LC_PARITY: begin
                    rcounter16  <= rcounter16 - 4'd1;
                    rparity_xor <= ^{rshift, rparity};
                    rstate      <= SR_CHECK_PARITY;
                end
                SR_CHECK_PARITY: begin
                    case ({lcr[4], lcr[5]})
                    2'b00: rparity_error <=  rparity_xor == 1'b0;  // odd
                    2'b01: rparity_error <= ~rparity;              // stick 1
                    2'b10: rparity_error <=  rparity_xor == 1'b1;  // even
                    2'b11: rparity_error <=  rparity;              // stick 0
                    endcase
                    rcounter16 <= rcounter16 - 4'd1;
                    rstate     <= SR_WAIT1;
                end
                SR_WAIT1: begin
                    if (rcounter16 == 4'd0) begin
                        rstate     <= SR_REC_STOP;
                        rcounter16 <= 4'b1110;
                    end else rcounter16 <= rcounter16 - 4'd1;
                end
                SR_REC_STOP: begin
                    if (rcounter16 == 4'd7) begin
                        rframing_error <= !rx_in;
                        rstate <= SR_PUSH;
                    end
                    rcounter16 <= rcounter16 - 4'd1;
                end
                SR_PUSH: begin
                    if (rx_in | break_det) begin
                        if (break_det)
                            rf_data_in <= {8'b0, 3'b100};   // break: zero+BI
                        else
                            rf_data_in <= {rshift, 1'b0, rparity_error,
                                           rframing_error};
                        rf_push <= 1'b1;
                        rstate  <= SR_IDLE;
                    end else if (~rframing_error) begin
                        // line still low, framing not yet flagged: keep
                        // receiving (break-in-progress case, ref 1.20)
                        rf_data_in <= {rshift, 1'b0, rparity_error,
                                       rframing_error};
                        rf_push    <= 1'b1;
                        rcounter16 <= 4'b1110;
                        rstate     <= SR_REC_START;
                    end
                end
                default: rstate <= SR_IDLE;
                endcase
            end
        end
    end

    // RFIFO 16 x {data, BI,PE,FE} -- clk-only process keeps $mem inferable
    reg [7:0] rmem [0:15];
    reg [2:0] rflag [0:15];
    reg [3:0] rtop, rbot;
    reg [4:0] rcnt;
    reg       rover;                          // overrun
    wire [2:0] top_flags = rflag[rbot];
    wire       rf_pop    = fifo_read;
    wire       rf_err    = |{rflag[0],rflag[1],rflag[2],rflag[3],
                             rflag[4],rflag[5],rflag[6],rflag[7],
                             rflag[8],rflag[9],rflag[10],rflag[11],
                             rflag[12],rflag[13],rflag[14],rflag[15]};

    integer fi;
    always @(posedge clk) begin
        if (rst) begin
            rtop <= 4'd0; rbot <= 4'd0; rcnt <= 5'd0; rover <= 1'b0;
            for (fi = 0; fi < 16; fi = fi + 1) rflag[fi] <= 3'b000;
        end else if (rx_reset) begin
            rtop <= 4'd0; rbot <= 4'd0; rcnt <= 5'd0; rover <= 1'b0;
            for (fi = 0; fi < 16; fi = fi + 1) rflag[fi] <= 3'b000;
        end else begin
            case ({rf_push_pulse, rf_pop})
            2'b10: if (rcnt != 5'd16) begin
                       rmem[rtop]  <= rf_data_in[10:3];
                       rflag[rtop] <= rf_data_in[2:0];
                       rtop <= rtop + 4'd1;  rcnt <= rcnt + 5'd1;
                   end
            2'b01: if (rcnt != 5'd0) begin
                       rflag[rbot] <= 3'b000;
                       rbot <= rbot + 4'd1;  rcnt <= rcnt - 5'd1;
                   end
            2'b11: begin
                       rmem[rtop]  <= rf_data_in[10:3];
                       rflag[rtop] <= rf_data_in[2:0];
                       rbot <= rbot + 4'd1;  rtop <= rtop + 4'd1;
                   end
            default: ;
            endcase
            if (rf_push_pulse & ~rf_pop & (rcnt == 5'd16)) rover <= 1'b1;
            else if (lsr_mask)                             rover <= 1'b0;
        end
    end

    // break / timeout counters (ref uart_receiver)
    always @(posedge clk or posedge rst) begin
        if (rst)                              counter_b <= 8'd159;
        else if (rx_in)                       counter_b <= brc_value;
        else if (enable & counter_b != 8'd0)  counter_b <= counter_b - 8'd1;
    end
    always @(posedge clk or posedge rst) begin
        if (rst) counter_t <= 10'd639;
        else if (rf_push_pulse | rf_pop | ~|rcnt) counter_t <= toc_value;
        else if (enable & counter_t != 10'd0)     counter_t <= counter_t - 10'd1;
    end

    // ------------------------------------------------ TFIFO + tx FSM
    reg [7:0] tmem [0:15];
    reg [3:0] ttop, tbot;
    reg [4:0] tcnt;
    wire [7:0] tf_data_out = tmem[tbot];
    reg        tf_pop;

    always @(posedge clk) begin
        if (rst) begin
            ttop <= 4'd0; tbot <= 4'd0; tcnt <= 5'd0;
        end else if (tx_reset) begin
            ttop <= 4'd0; tbot <= 4'd0; tcnt <= 5'd0;
        end else begin
            case ({fifo_write, tf_pop})
            2'b10: if (tcnt != 5'd16) begin
                       tmem[ttop] <= d0;
                       ttop <= ttop + 4'd1;  tcnt <= tcnt + 5'd1;
                   end
            2'b01: if (tcnt != 5'd0) begin
                       tbot <= tbot + 4'd1;  tcnt <= tcnt - 5'd1;
                   end
            2'b11: begin
                       tmem[ttop] <= d0;
                       tbot <= tbot + 4'd1;  ttop <= ttop + 4'd1;
                   end
            default: ;
            endcase
        end
    end

    localparam S_IDLE=3'd0, S_SEND_START=3'd1, S_SEND_BYTE=3'd2,
               S_SEND_PARITY=3'd3, S_SEND_STOP=3'd4, S_POP_BYTE=3'd5;
    reg [2:0] tstate;
    reg [4:0] txcounter;
    reg [2:0] bit_counter;
    reg [6:0] shift_out;
    reg       stx_o_tmp, parity_xor_t, bit_out;

    always @(posedge clk or posedge rst) begin
        if (rst) begin
            tstate <= S_IDLE; stx_o_tmp <= 1'b1; txcounter <= 5'd0;
            shift_out <= 7'd0; bit_out <= 1'b0; parity_xor_t <= 1'b0;
            tf_pop <= 1'b0; bit_counter <= 3'd0;
        end else if (enable) begin
            case (tstate)
            S_IDLE: if (~|tcnt) begin
                        tstate <= S_IDLE;  stx_o_tmp <= 1'b1;
                    end else begin
                        tf_pop    <= 1'b0;
                        stx_o_tmp <= 1'b1;
                        tstate    <= S_POP_BYTE;
                    end
            S_POP_BYTE: begin
                tf_pop <= 1'b1;
                case (lcr[1:0])
                2'b00: begin bit_counter <= 3'b100;
                           parity_xor_t <= ^tf_data_out[4:0]; end
                2'b01: begin bit_counter <= 3'b101;
                           parity_xor_t <= ^tf_data_out[5:0]; end
                2'b10: begin bit_counter <= 3'b110;
                           parity_xor_t <= ^tf_data_out[6:0]; end
                2'b11: begin bit_counter <= 3'b111;
                           parity_xor_t <= ^tf_data_out[7:0]; end
                endcase
                {shift_out[6:0], bit_out} <= tf_data_out;
                tstate <= S_SEND_START;
            end
            S_SEND_START: begin
                tf_pop <= 1'b0;
                if (~|txcounter)                txcounter <= 5'b01111;
                else if (txcounter == 5'b00001) begin
                    txcounter <= 5'd0;  tstate <= S_SEND_BYTE;
                end else                        txcounter <= txcounter - 5'd1;
                stx_o_tmp <= 1'b0;              // start bit
            end
            S_SEND_BYTE: begin
                if (~|txcounter)                txcounter <= 5'b01111;
                else if (txcounter == 5'b00001) begin
                    if (bit_counter > 3'b0) begin
                        bit_counter <= bit_counter - 3'd1;
                        {shift_out[5:0], bit_out} <=
                            {shift_out[6:1], shift_out[0]};
                        tstate <= S_SEND_BYTE;
                    end else if (~lcr[3]) tstate <= S_SEND_STOP;
                    else begin
                        case ({lcr[4], lcr[5]})
                        2'b00: bit_out <= ~parity_xor_t;   // odd
                        2'b01: bit_out <= 1'b1;            // stick 1
                        2'b10: bit_out <=  parity_xor_t;   // even
                        2'b11: bit_out <= 1'b0;            // stick 0
                        endcase
                        tstate <= S_SEND_PARITY;
                    end
                    txcounter <= 5'd0;
                end else                        txcounter <= txcounter - 5'd1;
                stx_o_tmp <= bit_out;
            end
            S_SEND_PARITY: begin
                if (~|txcounter)                txcounter <= 5'b01111;
                else if (txcounter == 5'b00001) begin
                    txcounter <= 5'd0;  tstate <= S_SEND_STOP;
                end else                        txcounter <= txcounter - 5'd1;
                stx_o_tmp <= bit_out;
            end
            S_SEND_STOP: begin
                if (~|txcounter)
                    casez ({lcr[2], lcr[1:0]})
                    3'b0??:  txcounter <= 5'b01101;    // 1 stop bit
                    3'b100:  txcounter <= 5'b10101;    // 1.5 (5-bit chars)
                    default: txcounter <= 5'b11101;    // 2 stop bits
                    endcase
                else if (txcounter == 5'b00001) begin
                    txcounter <= 5'd0;  tstate <= S_IDLE;
                end else                        txcounter <= txcounter - 5'd1;
                stx_o_tmp <= 1'b1;
            end
            default: tstate <= S_IDLE;
            endcase
        end else tf_pop <= 1'b0;               // tf_pop must stay 1 cycle wide
    end

    assign tx_line = lcr[6] ? 1'b0 : stx_o_tmp;          // LCR break control
    assign txd     = loopback ? 1'b1 : tx_line;

    // ---------------------------------------------------------- MSR
    // no modem pads: inputs tied inactive -> idle MSR = F0h; in loopback
    // DTR->DSR, RTS->CTS, OUT1->RI, OUT2->DCD (spec 4.6)
    reg [7:0] msr;
    reg [3:0] delayed_modem;
    reg       msi_reset;
    wire [3:0] eff_high = loopback ? {~mcr[3], ~mcr[2], ~mcr[1], ~mcr[0]}
                                   : 4'b0000;  // {dcd,ri,dsr,cts} active-hi
    wire [3:0] msr_high = loopback ? { mcr[3],  mcr[2],  mcr[1],  mcr[0]}
                                   : 4'b1111;  // complements of the pads
    always @(posedge clk or posedge rst) begin
        if (rst) begin msr <= 8'd0; delayed_modem <= 4'd0; end
        else begin
            msr[3:0] <= msi_reset ? 4'b0
                : msr[3:0] | (eff_high ^ delayed_modem);
            msr[7:4] <= msr_high;
            delayed_modem <= eff_high;
        end
    end
    always @(posedge clk or posedge rst)
        if (rst) msi_reset <= 1'b1;
        else     msi_reset <= msr_read;

    // ---------------------------------------------------------- LSR
    reg lsr0r, lsr1r, lsr2r, lsr3r, lsr4r, lsr5r, lsr6r, lsr7r;
    reg lsr0_d, lsr1_d, lsr2_d, lsr3_d, lsr4_d, lsr5_d, lsr6_d, lsr7_d;

    // THRE re-assert blocked one char time after a write (ref uart_regs)
    reg [7:0] block_value, block_cnt;
    always @(lcr) case (lcr[3:0])              // char length - stop bit
        4'b0000:   block_value = 8'd95;    4'b0100:  block_value = 8'd103;
        4'b0001,
        4'b1000:   block_value = 8'd111;   4'b1100:  block_value = 8'd119;
        4'b0010,
        4'b0101,
        4'b1001:   block_value = 8'd127;
        4'b0011,
        4'b0110,
        4'b1010,
        4'b1101:   block_value = 8'd143;
        4'b0111,
        4'b1011,
        4'b1110:   block_value = 8'd159;
        default:   block_value = 8'd175;         // 4'b1111
    endcase
    always @(posedge clk or posedge rst)
        if (rst)                          block_cnt <= 8'd0;
        else if (lsr5r & fifo_write)      block_cnt <= block_value;
        else if (enable & |block_cnt)     block_cnt <= block_cnt - 8'd1;
    wire thre_set_en = ~|block_cnt;

    wire lsr0 = ~|rcnt & rf_push_pulse;
    wire lsr1 = rover;
    wire lsr2 = |rcnt & top_flags[1];
    wire lsr3 = |rcnt & top_flags[0];
    wire lsr4 = |rcnt & top_flags[2];
    wire lsr5 = ~|tcnt & thre_set_en;
    wire lsr6 = ~|tcnt & thre_set_en & (tstate == S_IDLE);
    wire lsr7 = rf_err | rover;

    always @(posedge clk or posedge rst) begin
        if (rst) begin
            lsr0r <= 0; lsr1r <= 0; lsr2r <= 0; lsr3r <= 0;
            lsr4r <= 0; lsr5r <= 1; lsr6r <= 1; lsr7r <= 0;
            lsr0_d <= 0; lsr1_d <= 0; lsr2_d <= 0; lsr3_d <= 0;
            lsr4_d <= 0; lsr5_d <= 1; lsr6_d <= 1; lsr7_d <= 0;
        end else begin
            lsr0_d <= lsr0; lsr1_d <= lsr1; lsr2_d <= lsr2;
            lsr3_d <= lsr3; lsr4_d <= lsr4; lsr5_d <= lsr5;
            lsr6_d <= lsr6; lsr7_d <= lsr7;
            lsr0r <= ((rcnt == 5'd1 & rf_pop & ~rf_push_pulse) | rx_reset)
                     ? 1'b0 : lsr0r | (lsr0 & ~lsr0_d);
            lsr1r <= lsr_mask ? 1'b0 : lsr1r | (lsr1 & ~lsr1_d);
            lsr2r <= lsr_mask ? 1'b0 : lsr2r | (lsr2 & ~lsr2_d);
            lsr3r <= lsr_mask ? 1'b0 : lsr3r | (lsr3 & ~lsr3_d);
            lsr4r <= lsr_mask ? 1'b0 : lsr4r | (lsr4 & ~lsr4_d);
            lsr5r <= fifo_write ? 1'b0 : lsr5r | (lsr5 & ~lsr5_d);
            lsr6r <= fifo_write ? 1'b0 : lsr6r | (lsr6 & ~lsr6_d);
            lsr7r <= lsr_mask ? 1'b0 : lsr7r | (lsr7 & ~lsr7_d);
        end
    end
    wire [7:0] lsr = {lsr7r, lsr6r, lsr5r, lsr4r,
                      lsr3r, lsr2r, lsr1r, lsr0r};
    wire lsr_mask = lsr_read & ~lsr_mask_d;      // rising edge of LSR read

    // ---------------------------------------------------- interrupts
    wire ier_rda = ier[0], ier_thre = ier[1];
    wire ier_rls = ier[2], ier_ms   = ier[3];
    reg [3:0] trigger_level;
    always @(fcr) case (fcr)
        2'b00:   trigger_level = 4'd1;
        2'b01:   trigger_level = 4'd4;
        2'b10:   trigger_level = 4'd8;
        default: trigger_level = 4'd14;
    endcase
    wire rls_int  = ier_rls  & (lsr[1] | lsr[2] | lsr[3] | lsr[4]);
    wire rda_int  = ier_rda  & (rcnt >= {1'b0, trigger_level});
    wire ti_int   = ier_rda  & (counter_t == 10'd0) & (|rcnt);
    wire thre_int = ier_thre & lsr[5];
    wire ms_int   = ier_ms   & (|msr[3:0]);

    reg rls_int_d, rda_int_d, ti_int_d, thre_int_d, ms_int_d;
    always @(posedge clk or posedge rst) begin
        if (rst) begin
            rls_int_d <= 0; rda_int_d <= 0; ti_int_d <= 0;
            thre_int_d <= 0; ms_int_d <= 0;
        end else begin
            rls_int_d <= rls_int; rda_int_d <= rda_int; ti_int_d <= ti_int;
            thre_int_d <= thre_int; ms_int_d <= ms_int;
        end
    end
    wire rls_rise  = rls_int  & ~rls_int_d;
    wire rda_rise  = rda_int  & ~rda_int_d;
    wire ti_rise   = ti_int   & ~ti_int_d;
    wire thre_rise = thre_int & ~thre_int_d;
    wire ms_rise   = ms_int   & ~ms_int_d;

    reg rls_int_pnd, rda_int_pnd, ti_int_pnd, thre_int_pnd, ms_int_pnd;
    always @(posedge clk or posedge rst)
        if (rst) rls_int_pnd <= 1'b0;
        else rls_int_pnd <= lsr_mask ? 1'b0
               : rls_rise ? 1'b1 : rls_int_pnd & ier_rls;
    always @(posedge clk or posedge rst)
        if (rst) rda_int_pnd <= 1'b0;
        else rda_int_pnd <= (rx_reset | ((rcnt == {1'b0, trigger_level}) & fifo_read))
               ? 1'b0 : rda_rise ? 1'b1 : rda_int_pnd & ier_rda;
    always @(posedge clk or posedge rst)
        if (rst) ti_int_pnd <= 1'b0;
        else ti_int_pnd <= (rx_reset | fifo_read) ? 1'b0
               : ti_rise ? 1'b1 : ti_int_pnd & ier_rda;
    always @(posedge clk or posedge rst)
        if (rst) thre_int_pnd <= 1'b0;
        else thre_int_pnd <= (fifo_write |
                              (iir_read & ~iir[0] & iir[3:1] == 3'b001))
               ? 1'b0 : thre_rise ? 1'b1 : thre_int_pnd & ier_thre;
    always @(posedge clk or posedge rst)
        if (rst) ms_int_pnd <= 1'b0;
        else ms_int_pnd <= msr_read ? 1'b0
               : ms_rise ? 1'b1 : ms_int_pnd & ier_ms;

    always @(posedge clk or posedge rst)
        if (rst) iir <= 4'h1;
        else if (rls_int_pnd)  iir <= {3'b011, 1'b0};   // 6: line status
        else if (rda_int)      iir <= {3'b010, 1'b0};   // 4: data available
        else if (ti_int_pnd)   iir <= {3'b110, 1'b0};   // C: timeout
        else if (thre_int_pnd) iir <= {3'b001, 1'b0};   // 2: THR empty
        else if (ms_int_pnd)   iir <= {3'b000, 1'b0};   // 0: modem status
        else                   iir <= 4'h1;             // 1: none pending

    reg int_o;
    always @(posedge clk or posedge rst)
        if (rst) int_o <= 1'b0;
        else int_o <= rls_int_pnd  ? ~lsr_mask
                : rda_int_pnd      ? 1'b1
                : ti_int_pnd       ? ~fifo_read
                : thre_int_pnd     ? ~(fifo_write & iir_read)
                : ms_int_pnd       ? ~msr_read
                : 1'b0;
    assign irq = int_o;

    // ------------------------------------------------------- WB path
    // read mux (async; captured into DAT_O on the STB edge; lane L ->
    // register {grp4*4+L})
    reg [7:0] rb0, rb1, rb2, rb3;
    always @(*) begin
        if (!grp4) begin
            rb0 = dlab ? dll : (|rcnt ? rmem[rbot] : 8'h00);
            rb1 = dlab ? dlm : {4'd0, ier};
            rb2 = {4'b1100, iir};
            rb3 = lcr;
        end else begin
            rb0 = 8'h00;              // MCR: write-only (reads 0, like ref)
            rb1 = lsr;
            rb2 = msr;
            rb3 = scr;
        end
    end

    always @(posedge clk or posedge rst) begin
        if (rst) begin
            lcr <= 8'h03; scr <= 8'd0; ier <= 4'd0;
            mcr <= 5'd0; dll <= DL_RST[7:0]; dlm <= DL_RST[15:8];
            fcr <= 2'b11;                     // ref reset: trigger level 14
            rx_reset <= 1'b0; tx_reset <= 1'b0; start_dlc <= 1'b0;
            lsr_mask_d <= 1'b0; lsr_read <= 1'b0;
            msr_read <= 1'b0; iir_read <= 1'b0;
            ACK_O <= 1'b0; DAT_O <= 32'd0;
        end else begin
            ACK_O <= 1'b0;
            rx_reset <= 1'b0; tx_reset <= 1'b0; start_dlc <= 1'b0;
            lsr_mask_d <= lsr_read;
            lsr_read <= 1'b0; msr_read <= 1'b0; iir_read <= 1'b0;
            if (STB_I) begin
                ACK_O <= 1'b1;
                if (WE_I) begin
                    if (w_lcr) lcr <= d3;
                    if (w_scr) scr <= d3;
                    if (w_mcr) mcr <= d0[4:0];
                    if (w_ier) begin
                        if (dlab) dlm <= d1;
                        else      ier <= d1[3:0];
                    end
                    if (w_rbr & dlab) begin
                        dll <= d0;  start_dlc <= 1'b1;   // counter restarts
                    end
                    if (w_fcr) begin
                        fcr      <= d2[7:6];
                        rx_reset <= d2[1];
                        tx_reset <= d2[2];
                    end
                end else begin
                    DAT_O <= {rb3, rb2, rb1, rb0};
                    if (r_iir & ~dlab) iir_read <= 1'b1;
                    if (r_lsr)         lsr_read <= 1'b1;
                    if (r_msr)         msr_read <= 1'b1;
                end
            end
        end
    end

endmodule
`default_nettype wire
