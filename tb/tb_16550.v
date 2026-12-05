// tb_16550 -- directed testbench for u16550 (NS16550A semantics, ported
// from the opencores reference core; see rtl/16550 header + notes/uart_fix.md).
// DUT: CLK_FREQ=100 BAUD=20 -> divisor DL resets to 1 (x16 enable every
// clock, bit time = 16 cycles).
`timescale 1ns/1ps
module tb_16550;

    reg clk = 1, rst = 0, STB = 0, WE = 0, rxd = 1;
    reg [3:0] SEL = 0;
    reg [31:0] ADR = 0, DAT = 0;
    wire [31:0] DATO;
    wire ACK, txd, irq;

    u16550 #(.CLK_FREQ(100), .BAUD(20)) dut (
        .clk(clk), .rst(rst),
        .STB_I(STB), .WE_I(WE), .SEL_I(SEL), .ADR_I(ADR), .DAT_I(DAT),
        .DAT_O(DATO), .ACK_O(ACK),
        .rxd(rxd), .txd(txd), .irq(irq)
    );

    always #10 clk = ~clk;

    integer errors = 0, passes = 0;

    task err(input [255:0] s);
        begin
            errors = errors + 1;
            $display("FAIL t=%0d: %0s", $time, s);
        end
    endtask

    task ok(input [255:0] s);
        begin
            passes = passes + 1;
            $display("PASS t=%0d: %0s", $time, s);
        end
    endtask

    task ck(input c, input [255:0] s);
        begin
            if (c) ok(s);
            else err(s);
        end
    endtask

    // ---- WB helpers -----------------------------------------------------
    // core-protocol register access: byte stores replicate data across all
    // 4 lanes with SEL=1<<(addr[1:0]); loads: SEL=1111, addr = aligned
    // window base, the CONSUMER extracts the lane.
    reg [7:0] rb;
    reg [31:0] w;
    task wb_wr(input [31:0] a, input [31:0] d, input [3:0] s);
        begin
            @(negedge clk);
            STB = 1; WE = 1; SEL = s; ADR = a; DAT = d;
            @(posedge clk) #1;
            STB = 0;
            @(negedge clk);                   // ≥1 idle cycle (btl-like):
        end                                   // lets read side-effects land
    endtask

    task wb_rd(input [31:0] a, input [3:0] s, output [31:0] d);
        begin
            @(negedge clk);
            STB = 1; WE = 0; SEL = s; ADR = a; DAT = 0;
            @(posedge clk) #1;
            d = DATO;
            STB = 0;
            @(negedge clk);                   // ≥2 idle cycles so read
            @(negedge clk);                   // side-effects land before next
        end
    endtask

    task wr_reg(input [2:0] r, input [7:0] v);
        begin wb_wr({r[2], 2'b00}, {v, v, v, v}, 4'b0001 << r[1:0]); end
    endtask
    task rd_reg(input [2:0] r, input unused);
        begin
            wb_rd({r[2], 2'b00}, 4'b0001 << r[1:0], w);
            rb = w[8 * r[1:0] +: 8];
        end
    endtask

    // ---- RX bit driver: 16-cycle bits (DL=1) ----------------------------
    localparam BITN = 16;                      // negedges per bit (16 clk)
    task send_bit(input b);
        begin
            @(negedge clk);
            rxd = b;
            repeat (BITN - 1) @(negedge clk);
        end
    endtask

    task send_rx(input [7:0] byte);
        integer i;
        begin
            send_bit(1'b0);
            for (i = 0; i < 8; i = i + 1)
                send_bit(byte[i]);
            send_bit(1'b1);
        end
    endtask

    task send_rx_par(input [7:0] byte, input par);
        integer i;
        begin
            send_bit(1'b0);
            for (i = 0; i < 8; i = i + 1)
                send_bit(byte[i]);
            send_bit(par);
            send_bit(1'b1);
        end
    endtask

    task send_rx_badstop(input [7:0] byte);
        integer i;
        begin
            send_bit(1'b0);
            for (i = 0; i < 8; i = i + 1)
                send_bit(byte[i]);
            send_bit(1'b0);
            rxd = 1;            // line returns to idle after the character
        end
    endtask

    task wait_bits(input [31:0] n);
        integer i;
        begin
            for (i = 0; i < n; i = i + 1)
                repeat (BITN) @(negedge clk);
        end
    endtask

    // ---- TX capture: start-edge detect, centre sampling (16-clk bits) ---
    reg        dec_act = 0;
    integer    dec_n, dec_wait;
    reg [7:0]  dec_d, last_b, dec_buf [0:15];
    integer    n_tx = 0, stop_err = 0;


    always @(negedge clk) begin
        if (!dec_act) begin
            if (!txd) begin
                dec_act = 1; dec_n = 0; dec_d = 0; dec_wait = 23;  // d0 mid
            end
        end else if (dec_wait != 0) begin
            dec_wait = dec_wait - 1;
        end else if (dec_n < 8) begin
            dec_d = {txd, dec_d[7:1]};
            dec_n = dec_n + 1;
            dec_wait = 15;
        end else begin
            if (txd) begin
                dec_buf[n_tx % 16] = dec_d;
                last_b = dec_d;
                n_tx = n_tx + 1;
            end else stop_err = stop_err + 1;
            dec_act = 0;
        end
    end

    // ---- main -----------------------------------------------------------
    integer i, nt0;

    initial begin
        rst = 1;
        repeat (3) @(negedge clk);
        rst = 0;
        wait_bits(2);

        // --- RESET VALUES ---
        rd_reg(3'h2, 0); ck(rb === 8'hC1, "rst: IIR C1");
        rd_reg(3'h3, 0); ck(rb === 8'h03, "rst: LCR 03");
        rd_reg(3'h5, 0); ck(rb === 8'h60, "rst: LSR 60");
        rd_reg(3'h6, 0); ck(rb === 8'hF0, "rst: MSR F0");
        rd_reg(3'h4, 0); ck(rb === 8'h00, "rst: MCR rd 0");
        rd_reg(3'h1, 0); ck(rb === 8'h00, "rst: IER 0");
        rd_reg(3'h7, 0); ck(rb === 8'h00, "rst: SCR 0");
        #1; ck(irq === 1'b0, "rst: irq low");

        // --- DLAB: divisor latch at 0/1 when LCR[7]=1 ---
        wr_reg(3'h3, 8'h83);                    // 8N1 + DLAB
        wr_reg(3'h0, 8'h2A);                    // DLL
        wr_reg(3'h1, 8'h12);                    // DLM
        rd_reg(3'h0, 0); ck(rb === 8'h2A, "dlab: DLL rb");
        rd_reg(3'h1, 0); ck(rb === 8'h12, "dlab: DLM rb");
        wr_reg(3'h3, 8'h03);                    // back to normal map
        rd_reg(3'h1, 0); ck(rb === 8'h00, "dlab: IER isolated");
        rd_reg(3'h0, 0); ck(rb === 8'h00, "dlab: RBR not DLL");
        wr_reg(3'h3, 8'h83);                    // restore DL=1 (fast sim)
        wr_reg(3'h1, 8'h00);                    // DLM first (spec 4.9)
        wr_reg(3'h0, 8'h01);                    // DLL last: counter restarts
        wr_reg(3'h3, 8'h03);
        rd_reg(3'h3, 0); ck(rb === 8'h03, "dlab: LCR restore");

        // --- TX single byte: THRE/TEMT behaviour ---
        wr_reg(3'h0, 8'h48);                    // 'H'
        wait_bits(5);
        rd_reg(3'h5, 0);
        ck(rb[5] === 1'b0 && rb[6] === 1'b0, "tx: busy lsr bits clr");
        wait_bits(15);                          // 10 bits + stop-capture lag
        ck(n_tx === 1, "tx: one byte decoded");
        ck(last_b === 8'h48, "tx: byte value 48");
        ck(stop_err === 0, "tx: stop clean");
        rd_reg(3'h5, 0); ck(rb === 8'h60, "tx: LSR 60 done");

        // --- TX FIFO queue: 3 back-to-back writes, nothing dropped ---
        nt0 = n_tx;
        wr_reg(3'h0, 8'h11);
        wr_reg(3'h0, 8'h22);
        wr_reg(3'h0, 8'h33);
        wait_bits(34);
        ck(n_tx - nt0 === 3, "txq: 3 bytes queued");
        ck(dec_buf[nt0 % 16] === 8'h11 &&
           dec_buf[(nt0 + 1) % 16] === 8'h22 &&
           dec_buf[(nt0 + 2) % 16] === 8'h33, "txq: order kept");

        // --- FCR TX reset: queued byte dropped, shift continues ---
        nt0 = n_tx;
        wr_reg(3'h0, 8'hAA);
        wr_reg(3'h0, 8'hBB);
        wait_bits(1);
        wr_reg(3'h2, 8'h04);                    // FCR bit2 = TX fifo reset
        wait_bits(14);
        ck(n_tx - nt0 === 1, "fcr-tx: queue reset");
        ck(last_b === 8'hAA, "fcr-tx: first byte kept");

        // --- RX single byte + DR ---
        send_rx(8'h2A);
        wait_bits(2);
        rd_reg(3'h5, 0); ck(rb[0] === 1'b1, "rx: DR set");
        wb_rd(32'h0, 4'b0001, w);
        ck(w[7:0] === 8'h2A, "rx: single byte");
        rd_reg(3'h5, 0); ck(rb[0] === 1'b0, "rx: DR cleared");

        // --- RX FIFO order ---
        send_rx(8'hAA); send_rx(8'hBB); send_rx(8'hCC); send_rx(8'hDD);
        wait_bits(2);
        wb_rd(32'h0, 4'b0001, w); ck(w[7:0] === 8'hAA, "rx: fifo order 1");
        wb_rd(32'h0, 4'b0001, w); ck(w[7:0] === 8'hBB, "rx: fifo order 2");
        wb_rd(32'h0, 4'b0001, w); ck(w[7:0] === 8'hCC, "rx: fifo order 3");
        wb_rd(32'h0, 4'b0001, w); ck(w[7:0] === 8'hDD, "rx: fifo order 4");
        wb_rd(32'h0, 4'b0001, w); ck(w[7:0] === 8'h00, "rx: empty reads 0");

        // --- RDA irq at trigger 1 (FCR reset value is 14!) ---
        wr_reg(3'h2, 8'h03);                    // trig=1 + rx reset
        wr_reg(3'h1, 8'h01);                    // IER: RDA
        send_rx(8'h5A);
        wait_bits(2); #1;
        ck(irq === 1'b1, "irq: RDA high");
        rd_reg(3'h2, 0); ck(rb === 8'hC4, "iir: RDA C4");
        wb_rd(32'h0, 4'b0001, w);               // pop (count==trigger: clears)
        wait_bits(2); #1;
        ck(irq === 1'b0, "irq: RDA drops");
        rd_reg(3'h2, 0); ck(rb === 8'hC1, "iir: none C1");

        // --- trigger 4 gates RDA; timeout interrupt after 4 char times ---
        wr_reg(3'h2, 8'h40);                    // trig=4
        wr_reg(3'h1, 8'h01);
        send_rx(8'h11);
        wait_bits(3); #1;
        ck(irq === 1'b0, "trig4: silent at 1");
        wait_bits(45); #1;                      // > 4 char times
        ck(irq === 1'b1, "ti: timeout high");
        rd_reg(3'h2, 0); ck(rb === 8'hCC, "iir: TI CC");
        wb_rd(32'h0, 4'b0001, w);               // pop clears TI
        wait_bits(3); #1;
        ck(irq === 1'b0, "ti: cleared");
        send_rx(8'h22); send_rx(8'h33); send_rx(8'h44);
        wait_bits(1); #1;
        ck(irq === 1'b0, "trig4: silent at 3");
        send_rx(8'h55);                         // 4th byte -> RDA
        wait_bits(2); #1;
        ck(irq === 1'b1, "trig4: irq at 4");
        rd_reg(3'h2, 0); ck(rb === 8'hC4, "trig4: IIR C4");
        wb_rd(32'h0, 4'b0001, w);               // pop at count==4 -> clears
        wait_bits(2); #1;
        ck(irq === 1'b0, "trig4: irq cleared");

        // --- framing error -> RLS irq (priority over RDA) ---
        wr_reg(3'h2, 8'h03);                    // trig1 + rx reset
        wr_reg(3'h1, 8'h05);                    // RDA + RLS
        send_rx_badstop(8'h60);
        wait_bits(2); #1;
        ck(irq === 1'b1, "fe: RLS irq high");
        rd_reg(3'h2, 0); ck(rb === 8'hC6, "fe: IIR C6");
        rd_reg(3'h5, 0); ck(rb[3] === 1'b1, "fe: LSR FE set");
        rd_reg(3'h5, 0); ck(rb[3] === 1'b0, "fe: FE cleared");
        wb_rd(32'h0, 4'b0001, w);               // byte still delivered
        ck(w[7:0] === 8'h60, "fe: byte kept");
        wb_rd(32'h0, 4'b0001, w);               // drain -> RDA clears
        wait_bits(2); #1;
        ck(irq === 1'b0, "fe: irq down");

        // --- parity error (8E1); IER still RDA+RLS ---
        wr_reg(3'h3, 8'h1B);                    // 8 data, PE, even
        send_rx_par(8'h03, 1'b1);               // 0x03 has even ones -> par=0
        wait_bits(2);
        rd_reg(3'h2, 0); ck(rb === 8'hC6, "pe: RLS prio");
        rd_reg(3'h5, 0); ck(rb[2] === 1'b1, "pe: LSR PE set");
        rd_reg(3'h5, 0);                        // mask clears PE
        wb_rd(32'h0, 4'b0001, w);
        ck(w[7:0] === 8'h03, "pe: byte kept");
        wr_reg(3'h3, 8'h03);                    // back to 8N1
        wr_reg(3'h1, 8'h00);
        wait_bits(2); #1;
        ck(irq === 1'b0, "pe: irq down");

        // --- break: line low > 1 char -> BI + zero byte ---
        wr_reg(3'h2, 8'h03);
        wr_reg(3'h1, 8'h04);                    // RLS only
        send_bit(1'b0);
        repeat (12 * BITN - 1) @(negedge clk);  // ~12 bits low
        rxd = 1;
        wait_bits(3); #1;
        rd_reg(3'h2, 0); ck(rb === 8'hC6, "brk: RLS prio");
        rd_reg(3'h5, 0); ck(rb[4] === 1'b1, "brk: BI set");
        rd_reg(3'h5, 0);                        // clears BI
        wb_rd(32'h0, 4'b0001, w);
        ck(w[7:0] === 8'h00, "brk: zero byte");
        wr_reg(3'h1, 8'h00);
        wait_bits(2); #1;
        ck(irq === 1'b0, "brk: irq down");

        // --- overflow: 16 bytes + one more -> OE on LSR, clears on read ---
        wr_reg(3'h2, 8'h03);
        wr_reg(3'h1, 8'h00);                    // no irqs: pure status
        for (i = 0; i < 16; i = i + 1) send_rx(i[7:0]);
        send_rx(8'hF0);                         // 17th: fifo full -> OE
        wait_bits(2);
        rd_reg(3'h5, 0); ck(rb[1] === 1'b1, "oe: set");
        ck(rb[7] === 1'b1, "oe: LSR7 set");
        rd_reg(3'h5, 0); ck(rb[1] === 1'b0, "oe: cleared");

        // --- FCR RX reset drains FIFO + errors ---
        wr_reg(3'h2, 8'h03);                    // bit1 rx reset
        wait_bits(2);
        rd_reg(3'h5, 0); ck(rb === 8'h60, "fcr-rx: drained");
        wb_rd(32'h0, 4'b0001, w);
        ck(w[7:0] === 8'h00, "fcr-rx: rbr empty");

        // --- THRE irq: set on enable, cleared by THR write ---
        wr_reg(3'h1, 8'h02);                    // IER THRE only
        wait_bits(2); #1;
        ck(irq === 1'b1, "irq: THRE high");
        rd_reg(3'h2, 0); ck(rb === 8'hC2, "iir: THRE C2");
        wr_reg(3'h0, 8'h7E);                    // write THR clears it
        wait_bits(2); #1;
        ck(irq === 1'b0, "irq: THRE cleared");
        wait_bits(14);                          // shift done -> THRE again
        #1;
        ck(irq === 1'b1, "irq: THRE re-set");
        wr_reg(3'h1, 8'h00);
        wait_bits(2); #1;
        ck(irq === 1'b0, "irq: ier0 masks");

        // --- MCR loopback ---
        wr_reg(3'h2, 8'h03);
        wr_reg(3'h1, 8'h09);                    // RDA + MSI
        nt0 = n_tx;
        wr_reg(3'h4, 8'h10);                    // LB on: modem lines couple
        wait_bits(2); #1;
        ck(irq === 1'b1, "lb: MSI entry irq");
        rd_reg(3'h2, 0); ck(rb === 8'hC0, "lb: IIR C0");
        rd_reg(3'h6, 0);                        // delta clear
        wr_reg(3'h0, 8'h7E);                    // TX -> internal RX
        wait_bits(13);
        ck(n_tx === nt0, "lb: pad idle");
        #1;
        ck(irq === 1'b1, "lb: RDA in loopback");
        wb_rd(32'h0, 4'b0001, w);
        ck(w[7:0] === 8'h7E, "lb: byte echoed");
        wr_reg(3'h4, 8'h00);                    // LB off
        wait_bits(2); #1;
        rd_reg(3'h6, 0);                        // release deltas + F0 lines
        ck(rb === 8'hFF, "lb: MSR exit FF");
        rd_reg(3'h6, 0); ck(rb === 8'hF0, "lb: MSR F0");
        wr_reg(3'h1, 8'h00);
        wait_bits(2); #1;
        ck(irq === 1'b0, "lb: irq down");

        // --- priority: RLS > RDA > THRE ---
        wr_reg(3'h2, 8'h03);
        wr_reg(3'h1, 8'h07);                    // RDA + RLS + THRE
        wait_bits(2);
        rd_reg(3'h2, 0);                        // idle: THRE pending
        ck(rb === 8'hC2, "prio: THRE base");
        send_rx(8'h31);
        wait_bits(2);
        rd_reg(3'h2, 0); ck(rb === 8'hC4, "prio: RDA > THRE");
        wb_rd(32'h0, 4'b0001, w);               // drain
        send_rx_badstop(8'h32);                 // FE -> RLS wins
        wait_bits(2);
        rd_reg(3'h2, 0); ck(rb === 8'hC6, "prio: RLS top");
        rd_reg(3'h5, 0);                        // clear RLS: RDA below
        rd_reg(3'h2, 0); ck(rb === 8'hC4, "prio: RDA after RLS");
        wb_rd(32'h0, 4'b0001, w);
        wait_bits(2);
        wr_reg(3'h1, 8'h00);
        wait_bits(2); #1;
        ck(irq === 1'b0, "prio: irq down");

        // --- U17: byte store to THR must not touch IER/LCR ---
        wr_reg(3'h1, 8'h00);
        wr_reg(3'h0, 8'h5A);                    // THR byte store (lane 0)
        wait_bits(14);
        rd_reg(3'h1, 0); ck(rb === 8'h00, "u17: thr st keeps ier");
        rd_reg(3'h3, 0); ck(rb === 8'h03, "u17: lcr kept");
        #1;
        ck(irq === 1'b0, "u17: irq low after thr st");

        // --- U18: SCR at offset 7 (RW), no TX side effects ---
        nt0 = n_tx;
        wr_reg(3'h7, 8'h33);                    // SCR byte (grp4, lane 3)
        wait_bits(3);
        ck(n_tx === nt0, "u18: scr write no TX");
        rd_reg(3'h7, 0); ck(rb === 8'h33, "u18: scr readback");

        // --- summary ---
        $display("============================================");
        $display("TB 16550: %0d passes, %0d errors", passes, errors);
        if (errors == 0) $display("ALL TESTS PASSED");
        $display("============================================");
        $finish;
    end

    initial begin
        #10000000;
        $display("TIMEOUT");
        $finish;
    end

endmodule
