`timescale 1ns/1ps

// tb_ram_bridge -- ram_bridge x2 chips + psram_cal3 + psram_dps + behavioural
// PLL phase model + real APS6404L models, in the 128 MHz Amstrad configuration.
//
// Exercises:
//   1. boot calibration (shared capture clock, DPS stepping through the sim PLL)
//   2. boot-load streaming writes incl. base-window mirrors (loader rate)
//   3. CPU byte write / read on chip 1 (base window, ROM area, bank 1, tape)
//   4. video word fetches from chip 2 through the holding buffer
//   5. write-to-displayed-word coherence (mirror -> re-read)
//   6. tape write + read
//   7. latency measurements (oe edge -> ram_dout valid, in clk cycles)
//
// Ground truth: the chip models' memory arrays (hierarchical peeks) plus a
// local reference array kept by the tb itself.
//
// Build/run (from the Amstrad_MiSTer directory):
//   mkdir -p sim/vvp
//   iverilog -g2012 -o sim/vvp/tb_ram_bridge.vvp \
//        rtl/ram_bridge.sv rtl/psram.sv rtl/psram_cal3.sv rtl/psram_dps.sv \
//        sim/aps6404l_model.sv sim/tb_ram_bridge.sv
//   vvp sim/vvp/tb_ram_bridge.vvp
//
// VCD=1 adds a waveform dump for debugging (sim/vcd/tb_ram_bridge.vcd).

`ifndef T_NS
  `define T_NS 7.8125          // 128 MHz
`endif
`ifndef TACLK_NS
  `define TACLK_NS 3.5         // mid-real device tACLK
`endif
`ifndef DFWD_NS
  `define DFWD_NS 1.0          // fabric -> pad
`endif
`ifndef DBACK_NS
  `define DBACK_NS 1.0         // pad -> fabric
`endif
`ifndef DSKEW_NS
  `define DSKEW_NS 0.3
`endif
`ifndef CHIP2_EXTRA_NS
  `define CHIP2_EXTRA_NS 0.4   // chip 2 pad path a bit different
`endif
// device start state / fault injection per chip (see aps6404l_model)
`ifndef C1_START_QPI
  `define C1_START_QPI 0
`endif
`ifndef C2_START_QPI
  `define C2_START_QPI 0
`endif
`ifndef C1_MISS_35
  `define C1_MISS_35 0
`endif
`ifndef C2_MISS_35
  `define C2_MISS_35 0
`endif
// TB_CLR=1: bridge zero-fills the (sim-sized) RAM range at boot; the tb
// pre-fills it with A5 to see the clear land and stop at CLR_HI
// TB_NEG_LAUNCH=1: controllers launch CE#/SIO on the falling clk edge
// TB_FAST=0: bridge without the fast issue / early result path (A/B)
// TB_TAPE_SLOT=0: tape ops start whenever chip 1 is idle (old behaviour)
`ifndef TB_TAPE_SLOT
`define TB_TAPE_SLOT 1
`endif
`ifndef TB_FAST
`define TB_FAST 1
`endif
`ifndef TB_LEAN
`define TB_LEAN 2
`endif
`ifndef TB_NEG_LAUNCH
`define TB_NEG_LAUNCH 0
`endif
`ifndef TB_CLR
`define TB_CLR 0
`endif
`ifndef PHI0_NS
  `define PHI0_NS 1.1719       // window-start phase, ~0.15 T at 128 MHz
`endif
`ifndef STEP_NS
  `define STEP_NS 0.1953125    // 1/8 VCO (640 MHz); S=20 steps per half period
`endif

// ------------------------------------------------------------------ PLL model
module pll_dps_model #(
    parameter real        PHI0 = `PHI0_NS,
    parameter real        STEP = `STEP_NS,
    parameter [4:0]       CNT  = 5'd2
) (
    input  wire       clk,
    input  wire       scanclk,
    input  wire       phase_en,
    input  wire       updn,
    input  wire [4:0] cntsel,
    output reg        phase_done,
    output wire       clk_cap
);
    real phi;
    reg  cap_r;
    initial begin phi = PHI0; phase_done = 1'b1; cap_r = 1'b0; end
    always @(clk) cap_r <= #(phi) clk;          // transport delay keeps the 50 % duty cycle
    assign clk_cap = cap_r;

    always @(posedge phase_en) begin            // one phase step per low->high transition
        @(posedge scanclk);
        phase_done = 1'b0;
        if (cntsel == CNT) phi = phi + (updn ? STEP : -STEP);
        #25.0;
        phase_done = 1'b1;
    end
endmodule

// ------------------------------------------- one chip's pads + memory model
module ps_pads #(
    parameter real      DSKEW = 0.3,
    parameter real      TACLK = 3.5,
    parameter integer   DEPTH = 1 << 23,
    parameter integer   START_QPI = 0,
    parameter integer   MISS_35 = 0
) (
    input  wire       sclk_f,
    input  wire       ce_n_f,
    input  wire [3:0] sio_out_f,
    input  wire [3:0] sio_oe_f,
    output wire [3:0] sio_in_b
);
    reg        sclk_d  = 1'b0;
    reg        ce_d    = 1'b1;
    reg [3:0]  sio_fwd = 4'bzzzz;
    // undriven bus reads as 0 (a defined level, as on the board): with a
    // plain tri, z samples became x and an x pattern compare counted as a
    // match, so a chip that never answered still "passed" calibration
    tri0 [3:0] sio_dev;
    reg [3:0]  sio_back = 4'h0;

    always @(sclk_f)                 sclk_d  <= #(`DFWD_NS)         sclk_f;
    always @(ce_n_f)                 ce_d    <= #(`DFWD_NS + DSKEW) ce_n_f;
    always @(sio_out_f or sio_oe_f)  sio_fwd <= #(`DFWD_NS + DSKEW) ((sio_oe_f != 4'h0) ? sio_out_f : 4'bzzzz);
    assign sio_dev = sio_fwd;
    always @(sio_dev)                sio_back <= #(`DBACK_NS) sio_dev;

    assign sio_in_b = sio_back;

    aps6404l_model #(
        .DEPTH(DEPTH), .TACLK_NS(TACLK), .TOH_NS(0.0), .WAIT_EB(5),
        .START_QPI(START_QPI), .MISS_35(MISS_35)
    ) u_mem (.sclk(sclk_d), .ce_n(ce_d), .sio(sio_dev));
endmodule

// ------------------------------------------------------------------- testbench
module tb_ram_bridge;

    reg clk = 1'b0;
    reg clk_50 = 1'b0;
    always #(`T_NS/2)  clk    = ~clk;
    always #10.0       clk_50 = ~clk_50;

    wire clk_cap;

    reg init = 1'b1;
    `ifdef VCD
    initial $dumpfile("sim/vcd/tb_ram_bridge.vcd");
    initial $dumpvars(0, tb_ram_bridge);
    `endif

    // ---------------------------------------------------- host stimulus regs
    reg  [22:0] addr_r  = 23'd0;
    reg  [1:0]  bank_r  = 2'b00;
    reg  [7:0]  cpu_din = 8'h00;
    reg         oe_r    = 1'b0;
    reg         m1_r    = 1'b0;
    reg         we_r    = 1'b0;
    reg  [22:0] vram_r  = 23'd0;
    reg  [22:0] taddr_r = 23'd0;
    reg  [7:0]  tdi_r   = 8'h00;
    reg         t_wr_r  = 1'b0;
    reg         t_rd_r  = 1'b0;

    wire        p1_sclk, p2_sclk;
    wire        p1_ce_n, p2_ce_n;
    wire [3:0]  p1_sio_out, p1_sio_oe, p2_sio_out, p2_sio_oe;
    wire [3:0]  p1_sio_in, p2_sio_in;
    wire        pll_pen, pll_upd, pll_phdone;
    wire [4:0]  pll_cntsel;

    wire [63:0] cal_status;
    wire        cal_done, cal_fail, cal_busy;
    reg         chk_req = 1'b0;
    wire        chk_fail, chk_last;
    wire [7:0]  chk_runs;
    reg         wverify = 1'b0;
    wire        ver_bad;
    wire [15:0] ver_cnt;
    wire        late_rd;
    wire [7:0]  min_slack;

    wire [7:0]  cpu_dout;
    wire [15:0] vram_dout;
    wire [7:0]  tape_dout;
    wire        tape_wr_ack, tape_rd_ack;

    `ifdef DBG
    always @(posedge clk) begin
        if (dut.p1_we === 1'b1 && dut.p1_ready === 1'b1)
            $display("%0t DBG issue WR addr=%h din=%h wtbt=%b fifo_cnt=%0d wp=%0d rp=%0d",
                     $time, dut.p1_addr, dut.p1_din, dut.p1_wtbt, dut.cpu_cnt, dut.cpu_wp, dut.cpu_rp);
        if (dut.p1_rd === 1'b1 && dut.p1_ready === 1'b1)
            $display("%0t DBG issue RD addr=%h fifo_cnt=%0d", $time, dut.p1_addr, dut.cpu_cnt);
        if (dut.p2_we === 1'b1 && dut.p2_ready === 1'b1)
            $display("%0t DBG issue MIRROR addr=%h din=%h", $time, dut.p2_addr, dut.p2_din);
        if (dut.psram1.framer === 1'b1 && dut.psram1.fop === 2'd2 && dut.psram1.fpcnt === 7'd0)
            $display("%0t DBG PS1 WR frame start addr=%h wd0=%h", $time, dut.psram1.raddr, dut.psram1.wd0);
    end
    `endif

    pll_dps_model #(
        .PHI0(`PHI0_NS), .STEP(`STEP_NS), .CNT(5'd2)
    ) u_pllmo (
        .clk(clk), .scanclk(clk_50),
        .phase_en(pll_pen), .updn(pll_upd), .cntsel(pll_cntsel),
        .phase_done(pll_phdone), .clk_cap(clk_cap)
    );

    ram_bridge #(
        .S(20),
        .CAL_BASE(23'h2F0000),
        .OP_TMO(16384),
        .DEPTH(4),
        .PWRUP_CYCLES(2000),
        .RST_CYCLES(400),
        .MID_CYCLES(20),
        .CAL_WORDS(4),
        .CAL_PASSES(1),
        .CLR_EN(`TB_CLR),
        .NEG_LAUNCH(`TB_NEG_LAUNCH),
        .FAST_PATH(`TB_FAST),
        .TAPE_SLOT(`TB_TAPE_SLOT),
        .LEAN(`TB_LEAN),
        .CLR_HI(21'h020100),
        .CLR2_HI(21'h020100)
    ) dut (
        .init(init),
        .clk(clk),
        .clk_cap(clk_cap),
        .scanclk(clk_50),
        .pll_phase_done(pll_phdone),
        .pll_phase_en(pll_pen),
        .pll_updn(pll_upd),
        .pll_cntsel(pll_cntsel),
        .cal_done(cal_done),
        .cal_fail(cal_fail),
        .cal_busy(cal_busy),
        .cal_status(cal_status),
        .chk_req(chk_req),
        .chk_fail(chk_fail),
        .chk_runs(chk_runs),
        .chk_last(chk_last),
        .wverify(wverify),
        .ver_bad(ver_bad),
        .ver_cnt(ver_cnt),
        .late_rd(late_rd),
        .min_slack(min_slack),
        .m1(m1_r), .rd_stats(), .rd_diag(),

        // chip 1 (U1) pads
        .PSRAM_SCLK(p1_sclk),
        .PSRAM_CE_N(p1_ce_n),
        .PSRAM_SIO_OUT(p1_sio_out),
        .PSRAM_SIO_OE(p1_sio_oe),
        .PSRAM_SIO_IN(p1_sio_in),

        // chip 2 (U2) pads
        .PSRAM2_SCLK(p2_sclk),
        .PSRAM2_CE_N(p2_ce_n),
        .PSRAM2_SIO_OUT(p2_sio_out),
        .PSRAM2_SIO_OE(p2_sio_oe),
        .PSRAM2_SIO_IN(p2_sio_in),

        .bank(bank_r),
        .din(cpu_din),
        .dout(cpu_dout),
        .addr(addr_r),
        .oe(oe_r),
        .we(we_r),

        .vram_dout(vram_dout),
        .vram_addr(vram_r),

        .tape_addr(taddr_r),
        .tape_din(tdi_r),
        .tape_dout(tape_dout),
        .tape_wr(t_wr_r),
        .tape_wr_ack(tape_wr_ack),
        .tape_rd(t_rd_r),
        .tape_rd_ack(tape_rd_ack)
    );

    ps_pads #(.DSKEW(`DSKEW_NS), .TACLK(`TACLK_NS), .DEPTH(1 << 23),
              .START_QPI(`C1_START_QPI), .MISS_35(`C1_MISS_35)) c1 (
        .sclk_f(p1_sclk), .ce_n_f(p1_ce_n), .sio_out_f(p1_sio_out),
        .sio_oe_f(p1_sio_oe), .sio_in_b(p1_sio_in)
    );
    ps_pads #(.DSKEW(`DSKEW_NS + `CHIP2_EXTRA_NS), .TACLK(`TACLK_NS), .DEPTH(1 << 23),
              .START_QPI(`C2_START_QPI), .MISS_35(`C2_MISS_35)) c2 (
        .sclk_f(p2_sclk), .ce_n_f(p2_ce_n), .sio_out_f(p2_sio_out),
        .sio_oe_f(p2_sio_oe), .sio_in_b(p2_sio_in)
    );

    // ---------------------------------------------------- helpers
    integer errors = 0;
    integer passes = 0;
    reg [7:0] ref_base [0:65535];
    reg [7:0] got;
    reg [15:0] wgot;

    function [7:0] peek1(input [22:0] a);
        peek1 = c1.u_mem.mem[a];
    endfunction
    function [7:0] peek2(input [22:0] a);
        peek2 = c2.u_mem.mem[a];
    endfunction

    task tick(input integer k);
        begin repeat (k) @(posedge clk); end
    endtask

    task chk(input ok, input string msg);
        begin
            if (ok === 1'b1) passes = passes + 1;
            else begin
                errors = errors + 1;
                $display("%0t TB FAIL: %0s", $time, msg);
            end
        end
    endtask

    // host byte write pulse
    task wr8(input [22:0] a, input [1:0] bk, input [7:0] d);
        begin
            @(negedge clk);
            addr_r = a; bank_r = bk; cpu_din = d; we_r = 1; oe_r = 0;
            tick(2);
            @(negedge clk);
            we_r = 0;
        end
    endtask

    // host byte read: oe high, wait for the chip1 engine to pick the read
    // up (est leaves idle) and return to idle (that return is the result
    // assembly edge), sample the result register; latency in cycles from
    // the read edge to the idle return
    // lat = cycles from the oe edge to the result in ram_dout (rd_done step);
    // occ = cycles until the chip-1 engine is idle again (frame + drain)
    integer occ_min = 300, occ_max = 0;
    task rd8(input [22:0] a, input [1:0] bk, output [7:0] res, output integer lat);
        integer n;
        reg busy_seen;
        reg [3:0] d0;
        begin
            @(negedge clk);
            addr_r = a; bank_r = bk; oe_r = 1; we_r = 0; cpu_din = 8'hFF;
            n = 0;
            lat = 0;
            d0 = dut.rd_done;
            busy_seen = 0;
            while (n < 520 && (busy_seen == 0 || dut.est !== 2'd0)) begin
                @(posedge clk); n = n + 1;
                #0.01;
                if (dut.est !== 2'd0) busy_seen = 1;
                if (lat == 0 && dut.rd_done !== d0) lat = n;
            end
            if (lat == 0) lat = n;
            if (n < occ_min) occ_min = n;
            if (n > occ_max) occ_max = n;
            res = dut.ram_dout;
            @(negedge clk); oe_r = 0;
            tick(4);
        end
    endtask

    // write turnaround: capture edge -> chip1 engine back to idle
    task wr8lat(input [22:0] a, input [1:0] bk, input [7:0] d, output integer lat);
        integer n;
        begin
            @(negedge clk);
            addr_r = a; bank_r = bk; cpu_din = d; we_r = 1; oe_r = 0;
            tick(2);
            @(negedge clk);
            we_r = 0;
            n = 0;
            while ((dut.est !== 2'd0 || dut.est2 !== 2'd0) && n < 200) begin
                @(posedge clk); n = n + 1;
            end
            lat = n;
        end
    endtask

    // drive a crtc word address and wait for the holding buffer to settle
    task vfetch(input [14:0] W);
        begin
            @(negedge clk);
            vram_r = {2'b10, W, 1'b0};
            tick(70);
        end
    endtask

    // download-style drive with the loader-invisible mirror, throttle-side
    function [15:0] vword(input [14:0] W);
        vword = {ref_base[2*W + 3'b1], ref_base[2*W]};
    endfunction

    // ---------------------------------------------------- body
    integer lat_min = 300, lat_max = 0, lat, i, k;
    integer wlat_min = 300, wlat_max = 0;
    reg [22:0] a;
    reg [14:0] W;

`ifdef TRACE_LAT
    // Read-latency tracer: DEFS=-DTRACE_LAT ./sim/tb_ram_bridge.sh
    // Prints each stage of the first CPU read after calibration in clk cycles
    // from the oe edge (see .claude/skills/ch96-psram-port/latency.md).
    integer tc = -1;
    reg trc = 0, tdone = 0, old_oe_t = 0, old_ce = 1, old_fr = 0, old_rdy = 1;
    reg [1:0] old_est = 0;
    reg [7:0] old_dout = 0;
    always @(posedge clk) begin
        old_oe_t <= oe_r;
        if (!tdone && !trc && cal_done === 1'b1 && oe_r && !old_oe_t) begin
            trc = 1; tc = 0;
            $display("TRACE c%0d: oe rise (c*=%0d)", tc, dut.cal_c);
        end else if (trc) tc = tc + 1;
        if (trc) begin
            if (dut.est !== old_est) $display("TRACE c%0d: est %0d->%0d", tc, old_est, dut.est);
            if (dut.p1_rd) $display("TRACE c%0d: p1_rd strobe", tc);
            if (dut.psram1.framer && !old_fr) $display("TRACE c%0d: frame start", tc);
            if (!dut.psram1.ce_n && old_ce) $display("TRACE c%0d: CE# low", tc);
            if (dut.psram1.ce_n && !old_ce) $display("TRACE c%0d: CE# high", tc);
            if (dut.psram1.cap_en_fire) $display("TRACE c%0d: nibble captured", tc);
            if (dut.psram1.fend) $display("TRACE c%0d: fend (dout assembly)", tc);
            if (dut.p1_ready && !old_rdy) $display("TRACE c%0d: ready rise", tc);
            if (dut.ram_dout !== old_dout) $display("TRACE c%0d: ram_dout updated", tc);
            if (dut.est === 2'd0 && old_est === 2'd3) begin trc = 0; tdone = 1; end
        end
        old_est <= dut.est;
        old_ce <= dut.psram1.ce_n;
        old_fr <= dut.psram1.framer;
        old_rdy <= dut.p1_ready;
        old_dout <= dut.ram_dout;
    end
`endif

    initial begin
        $display("tb_ram_bridge: start (T=%0.3f ns)", `T_NS);

        for (i = 0; i < 65536; i = i + 1) ref_base[i] = 8'h00;
        if (`TB_CLR) begin
            // stale contents in and just past the clear range, all banks
            for (i = 0; i < 'h140; i = i + 1) begin
                for (k = 0; k < 3; k = k + 1) c1.u_mem.mem[{k[1:0], 21'h020000} + i] = 8'hA5;
                c2.u_mem.mem[23'h020000 + i] = 8'hA5;
            end
            for (i = 'h100; i < 'h140; i = i + 1) ref_base[i] = 8'hA5;
        end

        // ------------------------------------------- 1) calibration
        tick(200);
        init = 0;
        i = 0;
        while (cal_done !== 1'b1 && i < 4000000) begin #1000; i = i + 1; end
        chk(cal_done === 1'b1, "cal_done never asserted");
        tick(6);
        $display("cal_status=%h  c*=%0d s*=%0d eye=%0d margin=%0d det_tog=%0d fail=%b",
                 cal_status, cal_status[32:30], cal_status[39:33],
                 cal_status[9:0], cal_status[49:40], cal_status[62:55], cal_fail);
        chk(cal_fail === 1'b0, "calibration: no common eye");
        $display("start: chip1 %s miss35=%0d, chip2 %s miss35=%0d -> resets %0d/%0d, QPI entries %0d/%0d, retries %0d",
                 `C1_START_QPI ? "QPI" : "SPI", `C1_MISS_35, `C2_START_QPI ? "QPI" : "SPI", `C2_MISS_35,
                 c1.u_mem.n_reset, c2.u_mem.n_reset, c1.u_mem.n_qpien, c2.u_mem.n_qpien, dut.cal_retries);
        chk(c1.u_mem.qpi === 1'b1 && c2.u_mem.qpi === 1'b1, "both chips in QPI mode after init");
        chk(c1.u_mem.n_reset >= 1 && c2.u_mem.n_reset >= 1, "both chips reset during init");
        chk(dut.cal_retries == (((`C1_MISS_35 > `C2_MISS_35) ? `C1_MISS_35 : `C2_MISS_35)),
            "one calibration retry per missed Enter-QPI");
        chk(chk_runs == 8'd1 && chk_fail === 1'b0, "boot self-check ran once and passed");
        if (`TB_CLR) begin
            k = 0;
            for (i = 0; i < 'h140; i = i + 1) begin
                if (c1.u_mem.mem[23'h020000 + i] !== ((i < 'h100) ? 8'h00 : 8'hA5)) k = k + 1;
                if (c1.u_mem.mem[23'h220000 + i] !== ((i < 'h100) ? 8'h00 : 8'hA5)) k = k + 1;
                if (c1.u_mem.mem[23'h420000 + i] !== ((i < 'h100) ? 8'h00 : 8'hA5)) k = k + 1;
                if (c2.u_mem.mem[23'h020000 + i] !== ((i < 'h100) ? 8'h00 : 8'hA5)) k = k + 1;
            end
            chk(k == 0, $sformatf("boot clear: %0d bytes wrong (banks 0-2 + shadow, range end kept)", k));
        end

        // ------------------------------------------- 1b) CPU read deadline monitor
        // a read held 60 clk (result at ~27) is on time with ~33 clk margin;
        // one cut at 12 clk (result not there yet) is flagged late
        @(negedge clk); addr_r = 23'h000010; bank_r = 2'b00; oe_r = 1; we_r = 0;
        tick(60); @(negedge clk); oe_r = 0; tick(80);
        $display("deadline monitor: min_slack %0d clk after a 60-clk read, late=%b", min_slack, late_rd);
        chk(late_rd === 1'b0 && min_slack >= 8'd25 && min_slack <= 8'd40,
            $sformatf("on-time read: late=%b min_slack=%0d", late_rd, min_slack));
        @(negedge clk); addr_r = 23'h000011; oe_r = 1;
        tick(12); @(negedge clk); oe_r = 0; tick(80);
        chk(late_rd === 1'b1 && min_slack == 8'd0, "a read ended before its result is flagged late");

        // ------------------------------------------- 2) boot download:
        // 64 word-lane pairs at loader-like pace into the base window plus
        // 8 ROM-window writes (chip 1 only); every write is read back
        // (wverify, as while the core's loader runs)
        wverify = 1'b1;
        for (k = 0; k < 64; k = k + 1) begin
            i = ((k * 37) & 16'h07FE);              // even base offset
            got = (k * 29 + 7) & 8'hFF;
            wr8(23'h020000 + i, 2'b00, got);
            ref_base[i] = got;
            tick(8);
            got = (k * 67 + 11) & 8'hFF;
            wr8(23'h020000 + i + 1, 2'b00, got);
            ref_base[i + 1] = got;
            tick(30);                               // ~ loader rate
        end
        for (k = 0; k < 8; k = k + 1) begin
            wr8(23'h008000 + k, 2'b00, (~k) & 8'hFF);
            tick(30);
        end
        tick(200);
        tick(40);
        $display("download write-verify: %0d of 136 writes read back", ver_cnt);
        chk(ver_cnt >= 16'd32 && ver_bad === 1'b0,
            $sformatf("download write-verify (burst pace): %0d reads back, bad=%b", ver_cnt, ver_bad));
        // at one write per 64 clk (500 ns) every write is read back
        k = ver_cnt;
        for (i = 0; i < 32; i = i + 1) begin
            wr8(23'h008200 + i, 2'b00, i[7:0] ^ 8'hC3);
            tick(64);
        end
        tick(100);
        chk(ver_cnt == k + 32 && ver_bad === 1'b0,
            $sformatf("download write-verify (loader pace): %0d of 32 read back", ver_cnt - k));
        wverify = 1'b0;

        // ------------------------------------------- 3) mirror + memory truth
        tick(600);                                   // flush any in-flight mirrors
        for (k = 0; k < 64; k = k + 1) begin
            i = ((k * 37) & 16'h07FE);
            chk(peek1(23'h020000 + i) === ref_base[i],
                $sformatf("boot write chip1 @%08h: got %h want %h", 23'h020000+i, peek1(23'h020000+i), ref_base[i]));
            chk(peek2(23'h020000 + i) === ref_base[i],
                $sformatf("boot MIRROR chip2 @%08h: got %h want %h", 23'h020000+i, peek2(23'h020000+i), ref_base[i]));
            chk(peek1(23'h020000 + i + 1) === ref_base[i + 1],
                $sformatf("boot odd chip1 @%08h mismatch", 23'h020000+i+1));
            chk(peek2(23'h020000 + i + 1) === ref_base[i + 1],
                $sformatf("boot odd MIRROR chip2 @%08h mismatch", 23'h020000+i+1));
        end
        for (k = 0; k < 8; k = k + 1) begin
            // ROM window is chip-1-only: must NOT reach chip 2
            chk(peek1(23'h008000 + k) === ((~k) & 8'hFF),
                $sformatf("rom write chip1 @%08h", 23'h008000+k));
            chk(peek2(23'h008000 + k) === 8'h00,
                $sformatf("rom write leaked into chip2 @%08h", 23'h008000+k));
        end

        // ------------------------------------------- 4) CPU reads of base + ROM
        for (k = 0; k < 6; k = k + 1) begin
            i = ((k * 37 + 3) & 16'h07FF);
            rd8(23'h020000 + i, 2'b00, got, lat);
            if (lat < lat_min) lat_min = lat;
            if (lat > lat_max) lat_max = lat;
            chk(got === ref_base[i],
                $sformatf("cpu read base @%08h: got %h want %h", 23'h020000+i, got, ref_base[i]));
        end

        // ------------------------------------------- 5) cpu write/read round trips
        // base window again (value changed by a later write)
        for (k = 0; k < 4; k = k + 1) begin
            i = ((k * 731 + 5) & 16'h07FF);
            got = (k * 41 + 1) & 8'hFF;
            wr8(23'h020000 + i, 2'b00, got);
            ref_base[i] = got;
            tick(30);
            rd8(23'h020000 + i, 2'b00, got, lat);
            if (lat < lat_min) lat_min = lat;
            if (lat > lat_max) lat_max = lat;
            chk(got === ref_base[i],
                $sformatf("cpu w/r base @%08h: got %h want %h", 23'h020000+i, got, ref_base[i]));
        end
        // bank 1 (model region on chip 1)
        for (k = 0; k < 4; k = k + 1) begin
            i = (k * 131 + 7);
            got = (k * 53 + 17) & 8'hFF;
            wr8(23'h001000 + i, 2'b01, got);
            tick(30);
            rd8(23'h001000 + i, 2'b01, got, lat);
            chk(peek1(23'h201000 + i) === ((k * 53 + 17) & 8'hFF),
                $sformatf("bank1 write @%08h: mem=%h want %h", 23'h201000+i, peek1(23'h201000+i), (k*53+17)&8'hFF));
            chk(got === ((k * 53 + 17) & 8'hFF),
                $sformatf("bank1 read @%08h: got %h", 23'h201000+i, got));
        end

        // ------------------------------------------- 6) video word fetches
        W = 14'd137;
        for (k = 0; k < 6; k = k + 1) begin
            W = 137 + k * 511;
            vfetch(W);
            wgot = dut.vram_buf;
            chk(wgot === vword(W),
                $sformatf("video word @%h: got %h want %h", {2'b10, W, 1'b0}, wgot, vword(W)));
            chk(vram_dout === dut.vram_buf, $sformatf("vram_dout wire @%h", W));
        end
        chk(dut.vram_out_addr === {2'b00, vram_r[20:0]}, "vram_out_addr not tracking live address");
        chk(dut.vram_valid === 1'b1, "vram buffer not marked valid after a fetch");
        chk(dut.vram_dirty === 1'b0, "vram buffer flagged dirty unexpectedly");

        // ------------------------------------------- 7) write-to-displayed-word coherence
        W = 14'd777;
        vfetch(W);
        got  = 8'hA5;                      // new byte, even lane
        i    = 2 * W;
        wr8(23'h020000 + i, 2'b00, got);
        ref_base[i] = got;
        tick(90);
        chk(peek2(23'h020000 + i) === got, "coherence: mirror write missing on chip2");
        chk(dut.vram_buf === vword(W),
            $sformatf("coherence: displayed word not refreshed: got %h want %h", dut.vram_buf, vword(W)));        // odd lane of the same word
        got = 8'h3C;
        i   = 2 * W + 1;
        wr8(23'h020000 + i, 2'b00, got);
        ref_base[i] = got;
        tick(90);
        chk(dut.vram_buf === vword(W), "coherence: odd-lane write did not refresh the word");

        // ------------------------------------------- 8) read-back of the video-checked bytes
        rd8(23'h020000 + 2*777,     2'b00, got, lat);
        chk(got === 8'hA5, $sformatf("cpu reads back video byte (even): %h", got));
        rd8(23'h020000 + 2*777 + 1, 2'b00, got, lat);
        chk(got === 8'h3C, $sformatf("cpu reads back video byte (odd): %h", got));

        // ------------------------------------------- 9) tape write + read
        // levels held until the ack, as in the core (Amstrad.sv tape glue)
        taddr_r = 23'h000010; tdi_r = 8'h77; t_wr_r = 1;
        i = 0;
        while (tape_wr_ack !== 1'b1 && i < 600) begin @(posedge clk); i = i + 1; end
        t_wr_r = 0;
        chk(tape_wr_ack === 1'b1, "tape write ack never seen");
        tick(100);
        chk(peek1(23'h600010) === 8'h77,
            $sformatf("tape write: mem=%h want 77", peek1(23'h600010)));

        begin : trd
            reg ack0;
            ack0 = tape_rd_ack;
            t_rd_r = 1;
            i = 0;
            while (tape_rd_ack === ack0 && i < 600) begin @(posedge clk); i = i + 1; end
            t_rd_r = 0;
        end
        chk(tape_dout === 8'h77, $sformatf("tape read: got %h want 77", tape_dout));
        tick(50);

        // ------------------------------------------- 10) write turnaround + summary
        begin
            integer wl;
            wr8lat(23'h021234, 2'b00, 8'h5A, wl);
            if (wl < wlat_min) wlat_min = wl;
            if (wl > wlat_max) wlat_max = wl;
            got = 8'h5A; ref_base[16'h1234] = got;
            tick(30);
            wr8lat(23'h021235, 2'b00, 8'hA6, wl);
            if (wl < wlat_min) wlat_min = wl;
            if (wl > wlat_max) wlat_max = wl;
            ref_base[16'h1235] = 8'hA6;
            tick(60);
            rd8(23'h021234, 2'b00, got, lat);
            chk(got === 8'h5A, $sformatf("post-timing read-even got %h", got));
            rd8(23'h021235, 2'b00, got, lat);
            chk(got === 8'hA6, $sformatf("post-timing read-odd got %h", got));
            // mirror side wrote both bytes: verify chip2 at the mapped address
            chk(peek2(23'h021234) === 8'h5A && peek2(23'h021235) === 8'hA6,
                "post-timing: chip2 mirror bytes");
            $display("write turnaround: min %0d  max %0d clk cycles = %0.1f .. %0.1f ns",
                     wlat_min, wlat_max, wlat_min * `T_NS, wlat_max * `T_NS);
        end

        $display("cpu read latency: min %0d  max %0d clk cycles = %0.1f .. %0.1f ns",
                 lat_min, lat_max, lat_min * `T_NS, lat_max * `T_NS);
        $display("cpu read chip occupancy (edge -> engine idle): min %0d  max %0d clk", occ_min, occ_max);

        // ------------------------------------------- self-check on request
        // (OSD reset): passes on good RAM, flags a corrupted word, and host
        // traffic still works afterwards
        chk(dut.chk_busy === 1'b0, "chk_busy low before a request");
        tick(20); chk_req = 1'b1; tick(40); chk_req = 1'b0;
        // the request pulse is over, the check is not: the core's reset must still be held
        chk(dut.chk_busy === 1'b1, "chk_busy outlasts the reset pulse");
        i = 0;
        while (chk_runs != 8'd2 && i < 200000) begin
            if (dut.chk_busy !== 1'b1) begin chk(1'b0, "chk_busy dropped before the check ended"); i = 200000; end
            tick(1); i = i + 1;
        end
        $display("self-check on request: %0d clk after the pulse", i);
        tick(2);
        chk(chk_runs == 8'd2 && chk_fail === 1'b0, "requested self-check ran and passed");
        chk(dut.chk_busy === 1'b0, "chk_busy low after the check");
        wr8(23'h021300, 2'b00, 8'h3C); tick(60);
        rd8(23'h021300, 2'b00, got, lat);
        chk(got === 8'h3C, $sformatf("host traffic after self-check got %h", got));

        chk_req = 1'b1; tick(40); chk_req = 1'b0;
        // corrupt one checked word on chip 2 between its write and its read
        i = 0;
        while (dut.mst != 3'd4 && i < 200000) begin tick(1); i = i + 1; end
        c2.u_mem.mem[23'h2F0100 + 6] = ~c2.u_mem.mem[23'h2F0100 + 6];
        i = 0;
        while (chk_runs != 8'd3 && i < 200000) begin tick(1); i = i + 1; end
        chk(chk_runs == 8'd3 && chk_fail === 1'b1 && chk_last === 1'b1, "self-check flags a corrupted word");
        chk_req = 1'b1; tick(40); chk_req = 1'b0;
        i = 0;
        while (chk_runs != 8'd4 && i < 200000) begin tick(1); i = i + 1; end
        chk(chk_runs == 8'd4 && chk_last === 1'b0 && chk_fail === 1'b1,
            "next self-check clean: last result clears, sticky flag stays");

        // write verify catches a byte that does not read back
        wverify = 1'b1; tick(4);
        k = ver_cnt;
        wr8(23'h008100, 2'b00, 8'h5A);
        i = 0;
        while (!(dut.e_ver === 1'b1 && dut.est == 2'd1) && i < 2000) begin tick(1); i = i + 1; end
        c1.u_mem.mem[23'h008100] = 8'h00;
        i = 0;
        while (ver_cnt == k && i < 2000) begin tick(1); i = i + 1; end
        chk(ver_bad === 1'b1, "write verify flags a byte that read back wrong");
        wverify = 1'b0;

        // read capture: a plain read must not be captured; an opcode fetch
        // right behind a write (fifo path, waits for the write) that ends 6 clk
        // after its edge is captured in snap_slow/snap_m1
        begin : diag
            reg [7:0] r;
            integer l;
            rd8(23'h008200, 2'b00, r, l);
            tick(8);
            chk(dut.got_slow === 1'b0 && dut.got_m1 === 1'b0, "capture: no snapshot on normal reads");
            @(negedge clk);
            addr_r = 23'h008300; bank_r = 2'b00; cpu_din = 8'h11; we_r = 1; oe_r = 0;
            tick(2); @(negedge clk); we_r = 0;
            tick(1); @(negedge clk);
            addr_r = 23'h00ABCD; m1_r = 1; oe_r = 1;
            tick(6); @(negedge clk); oe_r = 0; m1_r = 0;
            tick(200);
            $display("DIAG2 slow=%h m1=%h cnt=%h", dut.rd_diag[191:128], dut.rd_diag[127:64], dut.rd_diag[63:0]);
            chk(dut.got_slow === 1'b1 && dut.got_m1 === 1'b1 &&
                dut.snap_m1[47:32] == 16'hABCD && dut.snap_m1[48] === 1'b1 &&
                dut.snap_m1[31:24] == 8'hFF, "capture: late opcode fetch snapshot (addr, m1, never issued)");
        end

        // tape vs CPU: Z80-like cycles (M1: oe 48 clk, refresh 80; data read:
        // oe 64, gap 16) while the tape engine always has a read pending
        begin : tape_cpu
            integer n, lm0, ld0, tops;
            reg [7:0] ta0;
            lm0 = dut.late_m1; ld0 = dut.late_d; tops = 0;
            t_rd_r = 1;
            for (n = 0; n < 300; n = n + 1) begin
                @(negedge clk); addr_r = 23'h008200 + n; bank_r = 2'b00; m1_r = 1; oe_r = 1;
                tick(48); @(negedge clk); oe_r = 0; m1_r = 0;
                tick(80);
                @(negedge clk); addr_r = 23'h008400 + n; oe_r = 1;
                tick(64); @(negedge clk); oe_r = 0;
                tick(16);
            end
            t_rd_r = 0;
            tick(100);
            $display("tape vs CPU: late_m1 +%0d late_d +%0d (TAPE_SLOT=%0d)",
                     dut.late_m1 - lm0, dut.late_d - ld0, `TB_TAPE_SLOT);
            if (`TB_TAPE_SLOT)
                chk(dut.late_m1 == lm0 && dut.late_d == ld0, "tape ops never make a CPU read late");
        end

        // shadow check: clean so far (video + CPU traffic above), then a byte
        // corrupted behind the bridge's back is caught on the next CPU read
        begin : shadow
            reg [7:0] r;
            integer l;
            $display("shadow: cpu mismatches %0d, video mismatches %0d, video words checked %0d",
                     dut.n_cmis, dut.n_vmis, dut.n_vchk);
            chk(dut.n_cmis == 0 && dut.n_vmis == 0 && dut.n_vchk > 0, "shadow: no mismatch on normal traffic");
            wr8(23'h020123, 2'b00, 8'h3C);
            tick(60);
            c1.u_mem.mem[23'h020123] = 8'hC3;
            rd8(23'h020123, 2'b00, r, l);
            tick(4);
            $display("shadow: injected fault -> cpu mismatches %0d, snap %h", dut.n_cmis, dut.snap_cpu);
            chk(dut.n_cmis == 1 && dut.snap_cpu[63:48] == 16'h0123 &&
                dut.snap_cpu[47:40] == 8'h3C && dut.snap_cpu[39:32] == 8'hC3,
                "shadow: corrupted byte caught (addr, want, got)");
        end

        $display("host-driven input timing at the device: tSP violations %0d/%0d, tHD violations %0d/%0d (chip1/chip2)",
                 c1.u_mem.tsp_fails, c2.u_mem.tsp_fails, c1.u_mem.thd_fails, c2.u_mem.thd_fails);
        if (`TB_NEG_LAUNCH)
            chk(c1.u_mem.thd_fails == 0 && c2.u_mem.thd_fails == 0 &&
                c1.u_mem.tsp_fails == 0 && c2.u_mem.tsp_fails == 0,
                "falling-edge launch meets tSP/tHD at the device");
        $display("");
        $display("tb_ram_bridge: DONE.  %0d checks passed, %0d errors.", passes, errors);
        if (errors == 0) $display("TB PASS");
        else             $display("TB FAIL");
        $finish;
    end

endmodule
