// tb_l1_d -- directed testbench for l1_d (mythrv32)
//
// 4 KiB direct-mapped D-cache, 32-byte lines (128 lines x 8 words),
// WB B4 RW master, write-through, no store-allocate, load-miss line fill
// = 8 sequential WB reads (cacheable window only; devices pass through).
// Latency (cycles from REQ cycle to DONE cycle), 1-cyc slave:
//   load hit = 1, device load = 3, store (hit/miss) = 3,
//   cacheable load miss (fill) = 3 + 2*7 = 17.  DELAY=2: +1/beat.
// STB per request: hit = 0, device ld/st + store = 1, fill = 8.
// RAM pattern: ram[w] = w (word index), so memory data = ADR[17:2].
`timescale 1ns/1ps
module tb_l1_d;

    reg clk = 1, rst = 0;
    reg REQ = 0;
    reg [31:0] PA_I = 0;
    reg WEN = 0;
    reg [31:0] WDI = 0;
    reg [3:0]  SELI = 4'b1111;
    wire DONE, STB, WE;
    wire [3:0] SEL;
    wire [31:0] ADRW, DATAO, WDATO;
    reg ACKR = 0;
    reg [31:0] DATO = 0;

    l1_d dut (
        .clk(clk), .rst(rst),
        .REQ_I(REQ), .SEL_I(SELI), .PA_I(PA_I), .WEN_I(WEN), .WDAT_I(WDI),
        .DONE_O(DONE), .DATA_O(DATAO),
        .STB_O(STB), .SEL_O(SEL), .ADR_O(ADRW), .WE_O(WE),
        .WDAT_O(WDATO),
        .ACK_I(ACKR), .DAT_I(DATO)
    );

    always #10 clk = ~clk;
    integer cyc = 0;
    always @(posedge clk) cyc = cyc + 1;

    integer errors = 0, passes = 0;
    // NOTE: label must be <= 32 chars (iverilog %s on [255:0] prints 32).
    task err(input [255:0] s);
        begin
            errors = errors + 1;
            $display("FAIL: %0s (lat=%0d stb=%0d data=%h)",
                     s, q_lat, q_stb, q_data);
        end
    endtask

    task ok(input [255:0] s);
        begin
            passes = passes + 1;
            $display("PASS: %0s", s);
        end
    endtask

    // ---- WB RAM slave (word array; DELAY = ACK cycles after STB edge;
    // writes honor SEL byte lanes like the real wb_ram)
    reg [31:0] ram [0:65535];
    integer DELAY = 1;
    reg [31:0] paddr;
    reg        pw;
    reg [31:0] pwd;
    reg [3:0]  psel;
    integer pbsy = 0, pcnt = 0;
    integer wj;
    always @(posedge clk) begin
        if (STB) begin
            if (WE) begin
                for (wj = 0; wj < 4; wj = wj + 1)
                    if (SEL[wj])
                        ram[ADRW[17:2]][wj*8 +: 8] <= WDATO[wj*8 +: 8];
            end else
                DATO <= ram[ADRW[17:2]];
            if (DELAY == 1) begin
                ACKR <= 1'b1;
            end else begin
                paddr <= ADRW;
                pw  <= WE;
                pwd <= WDATO;
                psel <= SEL;
                pbsy <= 1;
                pcnt <= DELAY - 1;
            end
        end else if (pbsy) begin
            if (pcnt == 1) begin
                pbsy <= 0;
                ACKR <= 1'b1;
                if (pw)
                    for (wj = 0; wj < 4; wj = wj + 1)
                        if (psel[wj])
                            ram[paddr[17:2]][wj*8 +: 8] <= pwd[wj*8 +: 8];
                else
                    DATO <= ram[paddr[17:2]];
            end else begin
                pcnt <= pcnt - 1;
            end
        end else begin
            ACKR <= 1'b0;
        end
    end
    integer stb_cnt = 0, ack_cnt = 0, stb_tot = 0;
    integer rc, ri;
    reg [31:0] rlog [0:255];
    reg [31:0] wlog [0:255];
    reg [3:0]  slog [0:255];
    reg        wflag [0:255];
    always @(posedge clk) begin
        if (STB) begin
            stb_cnt = stb_cnt + 1;
            stb_tot = stb_tot + 1;
            rlog[rc] = ADRW;
            wlog[rc] = WDATO;
            slog[rc] = SEL;
            wflag[rc] = WE;
            rc = rc + 1;
        end
        if (ACKR) ack_cnt = ack_cnt + 1;
    end

    // ---- load/store: pulse REQ, wait DONE; record result
    reg        q_done;
    reg [31:0] q_data;
    reg [8:0]  q_lat, q_stb;
    integer    lat0, nd;

    task dc_req(input [31:0] pa, input wen, input [31:0] wd, input [3:0] sel);
        begin
            q_done = 1'b0;
            @(negedge clk);
            while (DONE) @(negedge clk);   // ensure idle
            REQ = 1; PA_I = pa; WEN = wen; WDI = wd; SELI = sel;
            lat0 = cyc;
            nd = 0;
            while (!DONE) begin
                @(posedge clk); #1;
                REQ = 0;
                nd = nd + 1;
            end
            q_done = DONE;
            q_data = DATAO;
            q_lat = cyc - lat0;
            q_stb = stb_cnt;
            stb_cnt = 0;
            SELI = 4'b1111;
        end
    endtask

    // fill-beat address log check: 8 reads at base+0,4,...,28
    function fill_log_ok(input [31:0] base, input integer from);
        integer k;
        begin
            fill_log_ok = 1'b1;
            for (k = 0; k < 8; k = k + 1)
                if (rlog[from + k] !== (base + k * 4) ||
                    wflag[from + k] !== 1'b0)
                    fill_log_ok = 1'b0;
        end
    endfunction

    task do_rst;
        begin
            @(negedge clk);
            rst = 1;
            repeat (3) @(negedge clk);
            rst = 0;
            repeat (2) @(negedge clk);
        end
    endtask

    initial begin
        DELAY = 1; pbsy = 0; pcnt = 0; rc = 0;
        for (ri = 0; ri < 65536; ri = ri + 1) ram[ri] = ri[31:0];
        do_rst;

        // ---- D1 load miss: full 32B line fill (8 beats, aligned base)
        dc_req(32'h00001004, 1'b0, 32'h0, 4'b1111);   // set0 tag1 word1
        if (q_done && q_lat === 9'd17 && q_stb === 9'd8 &&
            q_data === 32'h00000401 && rc === 8 &&
            fill_log_ok(32'h00001000, 0))
            ok("D1: fill lat17 8 beats");
        else
            err("D1: fill lat17 8 beats");

        // ---- D2 same-line words all hit after fill (32B line proof)
        dc_req(32'h00001004, 1'b0, 32'h0, 4'b1111);   // word1 again
        if (q_done && q_lat === 9'd1 && q_stb === 9'd0 &&
            q_data === 32'h00000401)
            ok("D2: same word hit");
        else
            err("D2: same word hit");
        dc_req(32'h00001000, 1'b0, 32'h0, 4'b1111);   // word0
        if (q_done && q_lat === 9'd1 && q_stb === 9'd0 &&
            q_data === 32'h00000400)
            ok("D2: word0 hit (filled)");
        else
            err("D2: word0 hit (filled)");
        dc_req(32'h00001008, 1'b0, 32'h0, 4'b1111);   // word2
        if (q_done && q_lat === 9'd1 && q_stb === 9'd0 &&
            q_data === 32'h00000402)
            ok("D2: word2 hit (filled)");
        else
            err("D2: word2 hit (filled)");
        dc_req(32'h0000101C, 1'b0, 32'h0, 4'b1111);   // word7 (PA[4:2]=7)
        if (q_done && q_lat === 9'd1 && q_stb === 9'd0 &&
            q_data === 32'h00000407)
            ok("D2: word7 hit (filled)");
        else
            err("D2: word7 hit (filled)");

        // ---- D3 byte store HIT: merges one lane of the line word, WT SEL
        //      0x1007 = set0 word1 lane3 (MA replicates byte, sets SEL)
        dc_req(32'h00001007, 1'b1, 32'hABABABAB, 4'b1000);
        if (q_done && q_lat === 9'd3 && q_stb === 9'd1 &&
            rlog[8] === 32'h00001007 && wflag[8] === 1'b1 &&
            slog[8] === 4'b1000 &&
            ram[16'h0401] === 32'hAB000401)
            ok("D3: byte st hit wt sel");
        else
            err("D3: byte st hit wt sel");
        dc_req(32'h00001007, 1'b0, 32'h0, 4'b1111);   // hit, lane3=AB
        if (q_done && q_lat === 9'd1 && q_stb === 9'd0 &&
            q_data === 32'hAB000401)
            ok("D3: byte st merged hit");
        else
            err("D3: byte st merged hit");

        // ---- D4 store miss: 0x1044 set2 tag1 -- NO allocate
        rc = 0;
        dc_req(32'h00001044, 1'b1, 32'h11223344, 4'b1111);
        if (q_done && q_lat === 9'd3 && q_stb === 9'd1 &&
            rlog[0] === 32'h00001044 && wflag[0] === 1'b1 &&
            slog[0] === 4'b1111 &&
            wlog[0] === 32'h11223344 &&
            ram[16'h0411] === 32'h11223344)
            ok("D4: store miss mem wr");
        else
            err("D4: store miss mem wr");
        dc_req(32'h00001044, 1'b0, 32'h0, 4'b1111);   // load: must MISS
        if (q_done && q_lat === 9'd17 && q_stb === 9'd8 &&
            q_data === 32'h11223344 && fill_log_ok(32'h00001040, 1))
            ok("D4: store miss no-alloc");
        else
            err("D4: store miss no-alloc");
        dc_req(32'h00001040, 1'b0, 32'h0, 4'b1111);   // set2 neighbor hit
        if (q_done && q_lat === 9'd1 && q_stb === 9'd0 &&
            q_data === 32'h00000410)
            ok("D4: fill then nbr hit");
        else
            err("D4: fill then nbr hit");

        // ---- D5 full store hit WT + byte merge isolation
        rc = 0;
        dc_req(32'h00001004, 1'b1, 32'hBEEF0002, 4'b1111);
        if (q_done && q_lat === 9'd3 && q_stb === 9'd1 &&
            rlog[0] === 32'h00001004 && ram[16'h0401] === 32'hBEEF0002)
            ok("D5: store hit wt addr");
        else
            err("D5: store hit wt addr");
        dc_req(32'h00001004, 1'b0, 32'h0, 4'b1111);
        if (q_done && q_lat === 9'd1 && q_stb === 9'd0 &&
            q_data === 32'hBEEF0002)
            ok("D5: line word updated");
        else
            err("D5: line word updated");
        dc_req(32'h00001008, 1'b0, 32'h0, 4'b1111);   // word2 untouched
        if (q_done && q_lat === 9'd1 && q_data === 32'h00000402)
            ok("D5: other word intact");
        else
            err("D5: other word intact");
        rc = 0;
        dc_req(32'h00001007, 1'b1, 32'hABABABAB, 4'b1000);  // lane3 merge
        if (q_done && q_lat === 9'd3 && q_stb === 9'd1 &&
            rlog[0] === 32'h00001007 && slog[0] === 4'b1000 &&
            ram[16'h0401] === 32'hABEF0002)
            ok("D5: byte store hit merge");
        else
            err("D5: byte store hit merge");
        dc_req(32'h00001004, 1'b0, 32'h0, 4'b1111);
        if (q_done && q_lat === 9'd1 && q_data === 32'hABEF0002)
            ok("D5: merged word on hit");
        else
            err("D5: merged word on hit");

        // ---- D6 distinct sets independent; conflict eviction
        rc = 0;
        dc_req(32'h00001024, 1'b0, 32'h0, 4'b1111);   // set1 tag1 miss
        if (q_done && q_lat === 9'd17 && q_data === 32'h00000409)
            ok("D6: set1 miss fill");
        else
            err("D6: set1 miss fill");
        dc_req(32'h00001028, 1'b0, 32'h0, 4'b1111);   // set1 word2 hit
        if (q_done && q_lat === 9'd1 && q_data === 32'h0000040A)
            ok("D6: set1 word2 hit");
        else
            err("D6: set1 word2 hit");
        dc_req(32'h00001004, 1'b0, 32'h0, 4'b1111);   // set0 still resident
        if (q_done && q_lat === 9'd1 && q_data === 32'hABEF0002)
            ok("D6: set0 survives");
        else
            err("D6: set0 survives");
        dc_req(32'h00008010, 1'b0, 32'h0, 4'b1111);   // set0 tag8: evicts
        if (q_done && q_lat === 9'd17 && q_data === 32'h00002004)
            ok("D6: conflict evict fill");
        else
            err("D6: conflict evict fill");
        dc_req(32'h00001004, 1'b0, 32'h0, 4'b1111);   // evicted -> refill
        if (q_done && q_lat === 9'd17 && q_stb === 9'd8 &&
            q_data === 32'hABEF0002)   // WT'd value comes back from memory
            ok("D6: evicted line misses");
        else
            err("D6: evicted line misses");

        // ---- D7 DELAY=2: fill 4 + 7*3 = 25; store hit lat 4
        DELAY = 2;
        rc = 0;
        dc_req(32'h00000048, 1'b0, 32'h0, 4'b1111);   // set2 tag0 (line 0x40)
        if (q_done && q_lat === 9'd25 && q_stb === 9'd8 &&
            q_data === 32'h00000012 && fill_log_ok(32'h00000040, 0))
            ok("D7: fill slow lat 25");
        else
            err("D7: fill slow lat 25");
        dc_req(32'h00001010, 1'b1, 32'hCAFE0003, 4'b1111);  // set0 word4 hit
        if (q_done && q_lat === 9'd4 && q_stb === 9'd1 &&
            ram[16'h0404] === 32'hCAFE0003)
            ok("D7: store hit slow lat4");
        else
            err("D7: store hit slow lat4");
        DELAY = 1;
        dc_req(32'h00001010, 1'b0, 32'h0, 4'b1111);
        if (q_done && q_lat === 9'd1 && q_data === 32'hCAFE0003)
            ok("D7: mem value on hit");
        else
            err("D7: mem value on hit");

        // ---- D8 reset mid-fill: partial line must not survive
        @(negedge clk);
        REQ = 1; PA_I = 32'h00000070; WEN = 0; WDI = 0; SELI = 4'b1111;
        @(posedge clk); #1;
        REQ = 0;                    // now mid-fill
        repeat (5) @(posedge clk);  // a few beats in
        do_rst;
        stb_cnt = 0;                // beats before reset don't count
        rc = 0;
        dc_req(32'h00000070, 1'b0, 32'h0, 4'b1111);   // set3 tag0: full refill
        if (q_done && q_lat === 9'd17 && q_stb === 9'd8 &&
            q_data === 32'h0000001C && fill_log_ok(32'h00000060, 0))
            ok("D8: refill after rst mid-fill");
        else
            err("D8: refill after rst mid-fill");
        dc_req(32'h00000074, 1'b0, 32'h0, 4'b1111);   // same line word5
        if (q_done && q_lat === 9'd1 && q_data === 32'h0000001D)
            ok("D8: refill complete hit");
        else
            err("D8: refill complete hit");

        // ---- D9 back-to-back: misses, store hit, hits
        dc_req(32'h00000084, 1'b0, 32'h0, 4'b1111);   // set4 tag0 miss
        if (q_done && q_lat === 9'd17 && q_data === 32'h00000021)
            ok("D9: miss A");
        else
            err("D9: miss A");
        dc_req(32'h00000118, 1'b0, 32'h0, 4'b1111);   // set8 tag0 miss
        if (q_done && q_lat === 9'd17 && q_data === 32'h00000046)
            ok("D9: miss B");
        else
            err("D9: miss B");
        dc_req(32'h00000084, 1'b1, 32'h12345678, 4'b1111);  // A store hit
        if (q_done && q_lat === 9'd3 && q_stb === 9'd1 &&
            ram[16'h0021] === 32'h12345678)
            ok("D9: store hit A");
        else
            err("D9: store hit A");
        dc_req(32'h00000084, 1'b0, 32'h0, 4'b1111);
        if (q_done && q_lat === 9'd1 && q_data === 32'h12345678)
            ok("D9: hit A data");
        else
            err("D9: hit A data");
        dc_req(32'h00000118, 1'b0, 32'h0, 4'b1111);
        if (q_done && q_lat === 9'd1 && q_data === 32'h00000046)
            ok("D9: hit B intact");
        else
            err("D9: hit B intact");

        // ---- D12 device PAs NEVER cached (side-effect reads: PLIC claim,
        //      UART pop). TB slave word idx = ADR[17:2]: 0x0C200004 -> word 1.
        //      Re-fill set0 tag1 first (D8 reset cleared all valid bits).
        ram[16'h0001] = 32'h00000001;
        dc_req(32'h00001004, 1'b0, 32'h0, 4'b1111);   // set0 tag1 refill
        if (q_done && q_lat === 9'd17 && q_stb === 9'd8 &&
            q_data === 32'hABEF0002)                  // WT'd value from D5
            ok("D12: set0 re-filled");
        else
            err("D12: set0 re-filled");
        dc_req(32'h0C200004, 1'b0, 32'h0, 4'b1111);   // set0 word1 tag c200
        if (q_done && q_stb === 9'd1 && q_lat === 9'd3 &&
            q_data === 32'h00000001)
            ok("D12: dev ld 1 on bus");
        else
            err("D12: dev ld 1 on bus");
        ram[16'h0001] = 32'h00000003;                 // device state changes
        dc_req(32'h0C200004, 1'b0, 32'h0, 4'b1111);
        if (q_done && q_stb === 9'd1 && q_data === 32'h00000003)
            ok("D12: dev ld 2 fresh (no cache)");
        else
            err("D12: dev ld 2 fresh (no cache)");
        dc_req(32'h00001004, 1'b0, 32'h0, 4'b1111);   // same-set line survives
        if (q_done && q_lat === 9'd1 && q_stb === 9'd0)
            ok("D12: dev ld no evict");
        else
            err("D12: dev ld no evict");
        dc_req(32'h0C200004, 1'b1, 32'h00000001, 4'b1111);  // complete wr
        if (q_done && q_stb === 9'd1 && ram[16'h0001] === 32'h00000001)
            ok("D12: dev st hits bus");
        else
            err("D12: dev st hits bus");
        dc_req(32'h0C200004, 1'b0, 32'h0, 4'b1111);
        if (q_done && q_stb === 9'd1)                 // still no fill
            ok("D12: dev st/ld no fill");
        else
            err("D12: dev st/ld no fill");
        dc_req(32'h10000000, 1'b0, 32'h0, 4'b1111);   // UART R0
        if (q_done && q_stb === 9'd1)
            ok("D12: uart reg on bus");
        else
            err("D12: uart reg on bus");
        dc_req(32'h0200BFF8, 1'b0, 32'h0, 4'b1111);   // CLINT mtime lo
        if (q_done && q_stb === 9'd1)
            ok("D12: clint reg on bus");
        else
            err("D12: clint reg on bus");

        // ---- D13 ROM IS cacheable (line fills, later hits)
        rc = 0;
        dc_req(32'h00000028, 1'b0, 32'h0, 4'b1111);   // set1 tag0: evicts D6
        if (q_done && q_lat === 9'd17 && q_stb === 9'd8 &&
            q_data === 32'h0000000A && fill_log_ok(32'h00000020, 0))
            ok("D13: rom line fills");
        else
            err("D13: rom line fills");
        dc_req(32'h0000002C, 1'b0, 32'h0, 4'b1111);   // same line word3
        if (q_done && q_lat === 9'd1 && q_data === 32'h0000000B)
            ok("D13: rom neighbor hit");
        else
            err("D13: rom neighbor hit");

        // ---- D14 device load-miss latency at DELAY=2 (single beat)
        DELAY = 2;
        dc_req(32'h0C200008, 1'b0, 32'h0, 4'b1111);   // PLIC
        if (q_done && q_lat === 9'd4 && q_stb === 9'd1)
            ok("D14: dev ld slow lat4 stb1");
        else
            err("D14: dev ld slow lat4 stb1");
        DELAY = 1;

        // ---- D10 protocol balance: every STB got exactly one ACK
        if (stb_tot === ack_cnt && stb_tot > 0 && stb_cnt === 0)
            ok("D10: stb/ack balanced");
        else
            err("D10: stb/ack balanced");

        // ---- D11 sustained load-hit throughput (1.0 load-hit/cyc):
        // fresh state: reset, refill two lines, then b2b REQs on
        // consecutive cycles.
        do_rst;
        for (ri = 0; ri < 1536; ri = ri + 1) ram[ri] = ri[31:0];  // WT dirtied
        dc_req(32'h00001004, 1'b0, 32'h0, 4'b1111);   // fill set0 line 0x1000
        dc_req(32'h00001024, 1'b0, 32'h0, 4'b1111);   // fill set1 line 0x1020
        stb_tot = 0; ack_cnt = 0; stb_cnt = 0; rc = 0;
        @(negedge clk);
        while (DONE) @(negedge clk);
        REQ = 1; PA_I = 32'h00001004; WEN = 0; WDI = 32'h0;   // load A
        @(posedge clk); #1;
        PA_I = 32'h00001024;                                     // load B
        if (DONE && DATAO === 32'h00000401) ok("D11: b2b load A"); else err("D11: b2b load A");
        @(posedge clk); #1;
        if (DONE && DATAO === 32'h00000409) ok("D11: b2b load B"); else err("D11: b2b load B");
        @(posedge clk); #1;
        REQ = 0;
        if (DONE) ok("D11: b2b load C"); else err("D11: b2b load C");
        if (stb_cnt === 0) ok("D11: b2b no stb"); else err("D11: b2b no stb");
        // same-line b2b word switch (mux follows PA_I each cycle)
        @(negedge clk);
        while (DONE) @(negedge clk);
        REQ = 1; PA_I = 32'h00001004;                            // word1
        @(posedge clk); #1;
        PA_I = 32'h00001008;            // word2, same line
        if (DONE && DATAO === 32'h00000401) ok("D11: same-line w1"); else err("D11: same-line w1");
        @(posedge clk); #1;
        REQ = 0;
        if (DONE && DATAO === 32'h00000402) ok("D11: same-line w2"); else err("D11: same-line w2");

        // ---- summary
        $display("============================================");
        $display("TB L1D: %0d passes, %0d errors (cyc=%0d)",
                 passes, errors, cyc);
        if (errors === 0) $display("ALL TESTS PASSED");
        $display("============================================");
        $finish;
    end

    // global timeout
    initial begin
        #1000000000;
        $display("TIMEOUT");
        $finish;
    end

endmodule
