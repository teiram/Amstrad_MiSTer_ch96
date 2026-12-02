`timescale 1ns/1ps

// ram_bridge -- Amstrad CPC PSRAM bridge, dynamic-phase calibration build (v3).
//
// Two INDEPENDENT APS6404L QSPI chips, both calibrated at boot by ONE shared
// psram_cal3 over one shared capture clock:
//
//   chip 1 (U1): CPU / loader / tape RAM. Full {bank, addr[20:0]} byte map,
//                byte accesses (wtbt=00). Serves all host reads and writes.
//   chip 2 (U2): shadow of the base-64 KB RAM (the byte range the CRTC's
//                VRAM fetches live in). Serves video only, as 16-bit word
//                reads (wtbt=11), plus byte-for-byte mirrors of the CPU's
//                base-window writes.
//
// Address rules (byte addresses in the 8 MB PSRAM space):
//   * host ops with addr[22:16] == 7'd2 ("base window"): mapped to
//     {2'b00, addr[20:0]}, i.e. 0x020000..0x02FFFF ALWAYS -- a single shared
//     base-64K, exactly like the base_ram BRAM it replaces (the old design's
//     per-bank PSRAM copies in that window were written but never read).
//   * all other host ops go to chip 1 at {bank, addr[20:0]} and to nothing
//     else (bank = the per-model 2 MB region the old design used).
//   * video: chip 2 word reads at {2'b00, vram_addr[20:0]} (vram_addr is fed
//     as {2'b10, crtc_addr, 1'b0}: inside the base window, word addressed).
//
// Video holding buffer: vram_dout holds the last complete 16-bit word; a new
// fetch is queued whenever the live CRTC address moves off it, when the
// buffer is empty, or when a mirrored write changed the displayed word.
// No bring-up/boot_load special-casing: video reads live on the dedicated
// chip 2, so they cannot collide with loader traffic (chip 1), and a
// download's mirror writes keep the display following the screen being
// built (stale words self-heal via the dirty/address-change refetch).
// No BRAM involved: PSRAM only.
//
// Issue path: no req/ack toggle -- the scheduler presents rd/we plus address
// and data while the psram controller reports ready, pulse-style, then waits
// for ready to fall and rise again (that rise is the result-assembly edge,
// see psram.sv ST_RDY). Host requests land in small FIFOs so no loader write
// can be dropped while an op is in flight (the old single-slot design did
// drop them).
//
// Ownership of every register lives in exactly one always block:
//   * host capture block: edge capture, FIFO pushes/pointers, dout mux input
//   * chip1 engine: its strobes + ops, tape acks (via a pulse reg), results
//   * chip2 engine: its strobes + ops, vram tracking regs
//
// Calibration: psram_cal3 owns both psram host ports while `busy` and leaves
// (c*, s*) as cap_c for both controllers; cal_done/fail/status are exported.
// The capture clock (clk_cap) and the DPS phase ports of the PLL that runs it
// come from the top level; psram_dps (inside) drives them. DPS_CNTL must be
// the logical counter of the capture output (PLL outclk_2 -> C2) and
// DPS_DIRUP must give "later phase"; both are covered by the calibration
// self-test bits in cal_status (det_tog / step timeout).

module ram_bridge #(
    parameter integer S          = 20,          // phase steps per HALF period: 4*Fvco/Fout (640/128 -> 20)
    parameter [22:0]  CAL_BASE   = 23'h2F0000,  // cal scratch: unreachable from any host mapping
    parameter [4:0]   DPS_CNTL   = 5'd2,        // logical counter of the capture output (C2 = outclk_2)
    parameter         DPS_DIRUP  = 1'b1,        // updn value that means "later phase"
    parameter integer OP_TMO     = 16384,       // clk cycles before an op is abandoned
    parameter integer DEPTH      = 4,           // host request FIFO depth
    // psram power-up chain + calibration workload (board values; sim overrides)
    parameter integer PWRUP_CYCLES = 30000,
    parameter integer RST_CYCLES   = 4000,
    parameter integer MID_CYCLES   = 100,
    parameter integer CAL_WORDS   = 16,
    parameter integer CAL_PASSES  = 4,
    // a failed sweep re-runs the whole chip init (reset + QPI entry) and the
    // calibration up to CAL_RETRIES times before falling back to DEF_C
    parameter integer CAL_RETRIES = 8,
    // after calibration, before cal_done: optional zero-fill of the RAM pages
    // (chip 1: [CLR_LO, CLR_HI) in banks 0..CLR_BANKS-1; chip 2: [CLR_LO,
    // CLR2_HI) of the base-64K shadow), then a read-back self-check of
    // CHK_WORDS words at CAL_BASE + 0x100 on both chips. The check runs again
    // on every rising edge of chk_req. Words 0..63 are dense from the check
    // base, words 64..69 sit at base + (0x100 << k), one address bit each, so
    // an address fault aliases onto a word holding a different pattern.
    parameter         CLR_EN      = 1'b0,
    parameter [20:0]  CLR_LO      = 21'h020000,  // RAM page 8
    parameter [20:0]  CLR_HI      = 21'h060000,  // end of RAM page 23
    parameter [20:0]  CLR2_HI     = 21'h030000,  // end of the base 64K
    parameter integer CLR_BANKS   = 3,           // model banks 0..2 (3 = Dandanator ROM)
    parameter integer CHK_WORDS   = 70,
    // NEG_LAUNCH: CE#/SIO leave the controllers on the falling edge of clk
    // (= SCLK), centring them on the device's sampling edges (see psram.sv)
    parameter integer NEG_LAUNCH  = 0,
    // FAST_PATH: (1) a host op that finds chip 1 idle with an empty FIFO is
    // strobed into the controller in the cycle its edge is captured (no FIFO
    // round trip, no scheduler hop); (2) a byte read's result goes to ram_dout
    // in the cycle its last nibble is captured (controller qvalid), not after
    // the frame drain + fend + ready + E_HIGH. 0 = the previous behaviour.
    parameter integer FAST_PATH   = 1,
    // TAPE_SLOT: a tape op holds chip 1 for ~25 clk, longer than an opcode
    // fetch can wait (M1 result due ~29 clk after the oe edge). Start tape ops
    // only in the refresh half of an M1 cycle (oe fell from an opcode fetch
    // < TAPE_WIN clk ago: the next read edge is >= 2.5 T = 80 clk away), or when
    // the CPU has made no request for 256 clk (reset, loader).
    parameter integer TAPE_SLOT   = 1,
    parameter integer TAPE_WIN    = 16,
    parameter integer LEAN        = 2
) (
    // ===== pads, chip 1 (U1): CPU RAM, LOANIO 33/19/17/34, CLK 54, CE# 48 =====
    output              PSRAM_SCLK,
    output              PSRAM_CE_N,
    output [3:0]        PSRAM_SIO_OUT,
    output [3:0]        PSRAM_SIO_OE,
    input  [3:0]        PSRAM_SIO_IN,

    // ===== pads, chip 2 (U2): base-64K shadow / video, LOANIO 29/27/53/30, CLK 28, CE# 23 =====
    output              PSRAM2_SCLK,
    output              PSRAM2_CE_N,
    output [3:0]        PSRAM2_SIO_OUT,
    output [3:0]        PSRAM2_SIO_OE,
    input  [3:0]        PSRAM2_SIO_IN,

    // ===== clocks / calibration plumbing =====
    input               init,        // held while the PLL is not locked
    input               clk,         // 128 MHz; fabric clock AND both SCLK pads
    input               clk_cap,     // PLL outclk_2: capture clock (phase-stepped)
    input               scanclk,     // 50 MHz PLL reference (DPS scanclk domain)
    input               pll_phase_done,
    output              pll_phase_en,
    output              pll_updn,
    output [4:0]        pll_cntsel,
    output              cal_done,
    output              cal_fail,
    output              cal_busy,
    output [63:0]       cal_status,
    output reg [3:0]    cal_retries,  // re-inits done before calibration passed

    // ===== self-check (see CLR_EN/CHK_WORDS) =====
    input               chk_req,      // any clock domain: rising edge = run a check
    output reg          chk_fail,     // sticky: some check since init saw bad data
    output reg          chk_last,     // the most recent check saw bad data
    output reg [7:0]    chk_runs,     // checks completed
    // a check is requested or running: both chips are taken and host requests
    // only queue (4 deep, then dropped). The core must hold its CPU in reset
    // while this is high: an OSD reset is a short pulse, shorter than a check.
    output              chk_busy,

    // ===== write verify: while wverify, every chip-1 host write is read back =====
    input               wverify,      // any clock domain (loader active, CPU in reset)
    output reg          ver_bad,      // sticky: a written byte read back wrong
    output reg [15:0]   ver_cnt,      // writes verified (saturating)

    // ===== CPU read deadline monitor =====
    // A host read is "late" when its result was not in ram_dout at least
    // LATE_MARGIN clk before oe fell (the CPU samples about when it ends the
    // read; oe is seen here 1-2 clk after that).
    output reg          late_rd,      // sticky: some host read was late
    output reg [7:0]    min_slack,    // smallest result -> oe-fall margin seen (clk)
    output              rd_pend,      // a host read is in flight while oe is high (CPU WAIT)
    // read statistics since init (clk units), see the stats block:
    //   [7:0] lat_max  [15:8] q_max  [23:16] sm_min  [31:24] sd_min
    //   [39:32] om_min [47:40] od_min [63:48] late_m1 [79:64] late_d
    //   [111:80] n_rd  [119:112] lat_min
    input               m1,           // opcode fetch (level, clk_sys), sampled at the oe edge
    output     [127:0]  rd_stats,
    // shadow RAM check (see "shadow check"): {snap_cpu, snap_vid, counters}
    output     [191:0]  rd_diag,

    // ===== cpu/chipset interface (clk domain, 128 MHz) =====
    input  [1:0]        bank,
    input  [7:0]        din,
    output [7:0]        dout,
    input  [22:0]       addr,
    input               oe,
    input               we,

    output [15:0]       vram_dout,
    input  [22:0]       vram_addr,   // {2'b10, crtc_addr, 1'b0} from the top level

    input  [22:0]       tape_addr,
    input  [7:0]        tape_din,
    output reg [7:0]    tape_dout,
    input               tape_wr,
    output              tape_wr_ack,
    input               tape_rd,
    output reg          tape_rd_ack
);

    assign PSRAM_SCLK  = clk;
    assign PSRAM2_SCLK = clk;

    wire rst_n = ~init;

    // ======================================================================
    // psram controllers (one per chip)
    // ======================================================================
    wire        p1_ready, p2_ready;
    wire        p1_qvalid, p2_qvalid;
    wire [7:0]  p1_qbyte, p2_qbyte;
    wire        fast_take;            // chip 1 fast issue this cycle (see FAST_PATH)
    wire        fast_we;
    wire [22:0] fast_addr;
    wire [7:0]  fast_din;
    wire [15:0] p1_dout, p2_dout;
    reg  [22:0] p1_addr, p2_addr;
    reg  [1:0]  p1_wtbt, p2_wtbt;
    reg  [15:0] p1_din,  p2_din;
    reg         p1_rd, p1_we, p2_rd, p2_we;

    // calibration host traffic (addr/wtbt/din are shared between the chips,
    // rd/we are per chip)
    wire [22:0] cal_addr;
    wire [1:0]  cal_wtbt;
    wire [15:0] cal_din;
    wire        cal_rd1, cal_we1, cal_rd2, cal_we2;
    wire [2:0]  cal_c;
    wire        cal_busy_raw, cal_done_raw, cal_fail_raw;
    wire [63:0] cal_status_raw;
    wire        cal_own;
    reg         reinit;
    reg         recal;

    // maintenance (clear / self-check) host traffic
    reg         m_own, m_hold;
    reg         m_boot_done;        // initial clear + check finished
    reg  [22:0] m_addr1, m_addr2;
    reg  [15:0] m_din;
    reg         m_rd1, m_we1, m_rd2, m_we2;

    psram #(
        .PWRUP_CYCLES(PWRUP_CYCLES),
        .RST_CYCLES(RST_CYCLES),
        .MID_CYCLES(MID_CYCLES),
        .LEAN(LEAN),  // 1: lean drain (pick tap, depth 2+c/2); 2: pick bypassed (depth 1+c/2)
        .NEG_LAUNCH(NEG_LAUNCH)
    ) psram1 (
        .clk    (clk),
        .reset  (~rst_n),
        .init   (init | reinit),

        .ce_n   (PSRAM_CE_N),
        .sio_out(PSRAM_SIO_OUT),
        .sio_oe (PSRAM_SIO_OE),
        .sio_in (PSRAM_SIO_IN),

        .clk_cap(clk_cap),
        .cap_sel(cal_c),

        .ready  (p1_ready),
        .addr   (cal_own ? cal_addr : m_own ? m_addr1 : fast_take ? fast_addr : p1_addr),
        .wtbt   (cal_own ? cal_wtbt : m_own ? 2'b11    : fast_take ? 2'b00     : p1_wtbt),
        .rd     (cal_own ? cal_rd1  : m_own ? m_rd1   : p1_rd | (fast_take & ~fast_we)),
        .we     (cal_own ? cal_we1  : m_own ? m_we1   : p1_we | (fast_take &  fast_we)),
        .din    (cal_own ? cal_din  : m_own ? m_din    : fast_take ? {8'h00, fast_din} : p1_din),
        .dout   (p1_dout),
        .qvalid (p1_qvalid),
        .qbyte  (p1_qbyte)
    );

    psram #(
        .PWRUP_CYCLES(PWRUP_CYCLES),
        .RST_CYCLES(RST_CYCLES),
        .MID_CYCLES(MID_CYCLES),
        .LEAN(LEAN),  // 1: lean drain (pick tap, depth 2+c/2); 2: pick bypassed (depth 1+c/2)
        .NEG_LAUNCH(NEG_LAUNCH)
    ) psram2 (
        .clk    (clk),
        .reset  (~rst_n),
        .init   (init | reinit),

        .ce_n   (PSRAM2_CE_N),
        .sio_out(PSRAM2_SIO_OUT),
        .sio_oe (PSRAM2_SIO_OE),
        .sio_in (PSRAM2_SIO_IN),

        .clk_cap(clk_cap),
        .cap_sel(cal_c),

        .ready  (p2_ready),
        .addr   (cal_own ? cal_addr : m_own ? m_addr2 : p2_addr),
        .wtbt   (cal_own ? cal_wtbt : m_own ? 2'b11    : p2_wtbt),
        .rd     (cal_own ? cal_rd2  : m_own ? m_rd2   : p2_rd),
        .we     (cal_own ? cal_we2  : m_own ? m_we2   : p2_we),
        .din    (cal_own ? cal_din  : m_own ? m_din    : p2_din),
        .dout   (p2_dout),
        .qvalid (p2_qvalid),
        .qbyte  (p2_qbyte)
    );

    // ======================================================================
    // shared calibration (runs at every init pulse, i.e. every PLL lock)
    // ======================================================================
    wire        dps_phase_en, dps_updn, dps_phase_done;
    wire [4:0]  dps_cntsel;
    wire        dps_req_tgl, dps_req_up, dps_done_tgl, dps_err;

    reg clk_det = 1'b0;
    always @(posedge clk_cap) clk_det <= clk;   // capture-clock self-test

    psram_cal3 #(
        .BASE_ADDR(CAL_BASE),
        .N_WORDS(CAL_WORDS),
        .PASSES(CAL_PASSES),
        .S(S),
        .DEF_C(3'd3)
    ) cal (
        .clk (clk),
        .rst_n(rst_n),
        .recal(recal),

        .ready1(p1_ready), .dout1(p1_dout), .rd1(cal_rd1), .we1(cal_we1),
        .ready2(p2_ready), .dout2(p2_dout), .rd2(cal_rd2), .we2(cal_we2),
        .addr (cal_addr), .wtbt(cal_wtbt), .din(cal_din),
        .cap_c(cal_c),

        .dps_req_tgl(dps_req_tgl), .dps_req_up(dps_req_up),
        .dps_done_tgl(dps_done_tgl), .dps_err(dps_err),
        .clk_det(clk_det),

        .busy (cal_busy_raw),
        .done (cal_done_raw),
        .fail (cal_fail_raw),
        .status(cal_status_raw)
    );

    // ----------------------------------------------------------------------
    // retry: a sweep without a common eye re-runs the chip init and the sweep
    // (a cold chip that did not take the first reset / QPI entry recovers here
    // instead of the core booting on unusable RAM)
    // ----------------------------------------------------------------------
    localparam [1:0] R_IDLE = 2'd0, R_REINIT = 2'd1, R_DROP = 2'd2, R_RECAL = 2'd3;
    reg [1:0] rst_st;
    reg [7:0] rcnt;

    wire cal_bad  = cal_done_raw & cal_fail_raw;
    wire give_up  = (cal_retries == CAL_RETRIES);
    wire retrying = (rst_st != R_IDLE) | (cal_bad & ~give_up);

    always @(posedge clk) begin
        if (init) begin
            rst_st <= R_IDLE;
            rcnt <= 8'd0;
            reinit <= 1'b0;
            recal <= 1'b0;
            cal_retries <= 4'd0;
        end else begin
            case (rst_st)
                R_IDLE: begin
                    if (cal_bad & ~give_up) begin
                        cal_retries <= cal_retries + 4'd1;
                        reinit <= 1'b1;
                        rcnt <= 8'd0;
                        rst_st <= R_REINIT;
                    end
                end
                // hold init for a few cycles; its falling edge restarts the
                // controllers' power-up/reset/QPI chain
                R_REINIT: begin
                    rcnt <= rcnt + 8'd1;
                    if (rcnt == 8'd15) begin
                        reinit <= 1'b0;
                        rcnt <= 8'd0;
                        rst_st <= R_DROP;
                    end
                end
                // wait until both controllers left ready, then re-run the sweep
                R_DROP: begin
                    rcnt <= rcnt + 8'd1;
                    if ((~p1_ready & ~p2_ready) | (rcnt == 8'd255)) begin
                        recal <= 1'b1;
                        rcnt <= 8'd0;
                        rst_st <= R_RECAL;
                    end
                end
                R_RECAL: begin
                    if (cal_busy_raw) begin
                        recal <= 1'b0;
                        rst_st <= R_IDLE;
                    end
                end
            endcase
        end
    end

    // the bridge owns the controllers while calibrating or retrying; the core
    // only sees done once a sweep passed (or the retries ran out)
    assign cal_own = cal_busy_raw | retrying;
    assign cal_busy = cal_own;
    wire   cal_pass = cal_done_raw & ~retrying;   // sweep finished for good
    assign cal_done = cal_pass & m_boot_done;
    assign cal_fail = cal_fail_raw;
    assign cal_status = {(cal_retries != 4'd0), cal_status_raw[62:0]};


    psram_dps #(
        .CNTSEL(DPS_CNTL),
        .DIR_UP(DPS_DIRUP)
    ) dps (
        .scanclk (scanclk),
        .rst_n   (rst_n),
        .req_tgl (dps_req_tgl),
        .req_up  (dps_req_up),
        .done_tgl(dps_done_tgl),
        .err     (dps_err),
        .phase_en(dps_phase_en),
        .updn    (dps_updn),
        .cntsel  (dps_cntsel),
        .phase_done(dps_phase_done)
    );

    assign pll_phase_en   = dps_phase_en;
    assign pll_updn       = dps_updn;
    assign pll_cntsel     = dps_cntsel;
    assign dps_phase_done = pll_phase_done;   // PLL -> psram_dps (input!)

    // ======================================================================
    // host capture block (sole owner of: edge regs, FIFO pointers, tape slot)
    // ======================================================================
    function automatic [22:0] op_map(input [1:0] bk, input [22:0] a);
        op_map = (a[22:16] == 7'd2) ? {2'b00, a[20:0]}   // base window -> shared 64K
                                    : {bk,    a[20:0]};  // per-model 2 MB region
    endfunction

    // chip1 entry layout: [31]=wr, [30:8]=premapped addr(23), [7:0]=din
    // DEPTH must be 4: the array is indexed with the low 2 bits of a 3-bit
    // wrap-around pointer (difference counts 0..4 unambiguously mod 8)
    reg [31:0] fifo_cpu [0:DEPTH-1];
    reg [2:0]  cpu_wp;
    reg [2:0]  cpu_rp;
    wire [2:0] cpu_cnt = cpu_wp - cpu_rp;           // 0..DEPTH with 3-bit wrap
    wire cpu_full  = (cpu_cnt == DEPTH);
    wire cpu_valid = (cpu_cnt != 0);
    wire [31:0] cpu_head = fifo_cpu[cpu_rp[1:0]];

    // chip2 entry layout: [33]=pad0, [32]=video(read), [31]=wr, [30:23]=din8,
    // [22:0]=addr(23); 34 bits total in all three writes below
    reg [33:0] fifo_v [0:DEPTH-1];
    reg [2:0]  v_wp;
    reg [2:0]  v_rp;
    wire [2:0] v_cnt = v_wp - v_rp;
    wire v_full  = (v_cnt == DEPTH);
    wire v_valid = (v_cnt != 0);
    wire [33:0] v_head = fifo_v[v_rp[1:0]];

    wire        tape_act = tape_rd | tape_wr;

    reg  old_oe = 1'b0, old_we = 1'b0;
    localparam integer LATE_MARGIN = 3;
    reg  [3:0] rd_issued;          // host reads queued (capture block)
    reg  [3:0] rd_done;            // host read results delivered (chip1 engine)
    reg  [3:0] rd_done_q;
    reg  [7:0] since_done;         // clk since the last result
    reg  [7:0] ram_dout;
    reg  [7:0] d_full;             // host requests dropped on a full fifo
    reg        rd_m1;              // current host read is an opcode fetch
    reg  [5:0] m1_tail;            // clk since an opcode fetch ended (sat.)
    reg  [8:0] h_quiet;            // clk without oe/we (sat. at 256)
    wire       tape_ok = (TAPE_SLOT == 0) | (m1_tail < TAPE_WIN) | h_quiet[8];

    assign dout = (oe | we) ? ram_dout : 8'hFF;
    // oe high and its result not in ram_dout yet: the edge is not captured
    // yet (~old_oe) or its read is still queued/in flight
    assign rd_pend = oe & ~we & (~old_oe | (rd_issued != rd_done));

    always @(posedge clk) begin
        if (init) begin
            cpu_wp <= 0;
            v_wp <= 0;
            old_oe <= 1'b0; old_we <= 1'b0;
            rd_issued <= 4'd0; rd_done_q <= 4'd0; since_done <= 8'hFF;
            late_rd <= 1'b0; min_slack <= 8'hFF;
            d_full <= 8'd0;
            rd_m1 <= 1'b0; m1_tail <= 6'h3F; h_quiet <= 9'd0;
        end
        else begin
            old_oe <= oe;
            old_we <= we;

            // tape slot timing (TAPE_SLOT)
            if (~old_oe & oe & ~we) rd_m1 <= m1;
            if (old_oe & ~oe & ~we & rd_m1) m1_tail <= 6'd0;
            else if (~&m1_tail) m1_tail <= m1_tail + 6'd1;
            if (oe | we) h_quiet <= 9'd0;
            else if (~h_quiet[8]) h_quiet <= h_quiet + 9'd1;

            // deadline monitor: result age when the read ends
            rd_done_q <= rd_done;
            if (rd_done != rd_done_q) since_done <= 8'd0;
            else if (~&since_done) since_done <= since_done + 8'd1;
            if (old_oe & ~oe & ~we) begin
                if ((rd_issued != rd_done) | (since_done < LATE_MARGIN)) late_rd <= 1'b1;
                if ((rd_issued == rd_done) & (since_done < min_slack)) min_slack <= since_done;
                if (rd_issued != rd_done) min_slack <= 8'd0;
            end

            // capture every CPU/loader edge: CPU requests queue in order,
            // base-window writes are additionally mirrored into the chip-2
            // fifo on the same edge with the same mapped address
            if ((~old_oe & oe) | (~old_we & we)) begin
                if (fast_take) begin
                    if (~we) rd_issued <= rd_issued + 4'd1;   // engine took it directly
                end
                else if (!cpu_full) begin
                    fifo_cpu[cpu_wp[1:0]] <= {we, op_map(bank, addr), din};
                    cpu_wp <= cpu_wp + 3'd1;
                    if (~we) rd_issued <= rd_issued + 4'd1;
                end
                // a full fifo drops the request (the old single-slot design
                // dropped one too); unreachable at loader/CPU rates
                else if (~&d_full) d_full <= d_full + 8'd1;

                if (we & (addr[22:16] == 7'd2) & !v_full) begin
                    fifo_v[v_wp[1:0]] <= {1'b0, 1'b0, 1'b1, din, op_map(bank, addr)};
                    v_wp <= v_wp + 3'd1;
                end
            end
        end
    end

    // ======================================================================
    // read statistics (diagnostics, on-screen overlay)
    //   lat: oe edge -> result in ram_dout; q: oe edge -> request strobed
    //   to the controller; s*: result age when oe fell (0 = still in flight),
    //   o*: oe high time; m = opcode fetch (M1), d = other reads.
    // An M1 read is sampled by the T80 at the phi_p edge half a T-state
    // (16 clk at 4 MHz) BEFORE RD rises; other reads at the RD rise. Late:
    //   M1: result age < M1_MARGIN at oe fall;  data: < LATE_MARGIN.
    // ======================================================================
    localparam integer M1_MARGIN = 18;
    reg  [7:0]  st_age;            // clk since the oe edge
    reg         st_m1;
    reg  [7:0]  lat_max, lat_min, q_max, sm_min, sd_min, om_min, od_min;
    reg  [15:0] late_m1, late_d;
    reg  [31:0] n_rd;
    reg         st_done;           // result of the current read delivered
    wire        host_issue;        // engine strobes a host read (chip 1)
    assign rd_stats = {8'h00, lat_min, n_rd, late_d, late_m1,
                       od_min, om_min, sd_min, sm_min, q_max, lat_max};

    // Capture: per read, the bridge state at its oe edge (st_ctx), its issue age
    // (st_q: oe edge -> strobed to chip 1, FF = not yet) and result age (st_lat,
    // FF = not yet). At oe fall two one-shot snapshots {ctx, addr[15:0], q, lat,
    // n_rd[15:0]}: snap_slow = first read with q > 4 or never issued (a warm
    // boot shows q_max <= 2), snap_m1 = first late opcode fetch.
    // ctx: [15:14] est [13:11] cpu_cnt [10] fast_take [9] m_hold [8] m_own
    //      [7] cal_busy [6] tape_act [5] e_tape [4] p1_ready [3] engine op is a
    //      write [2] e_ver [1] an earlier read still outstanding [0] m1
    reg  [15:0] st_ctx, st_addr;
    reg  [7:0]  st_q, st_lat;
    reg  [63:0] snap_slow, snap_m1;
    reg         got_slow, got_m1;
    reg  [15:0] n_slow, n_never;
    reg  [7:0]  d_rdy, d_low, d_high;   // engine drops (E_RDY timeout, strobe missed, frame lost)
    wire [63:0] sc_snap_cpu, sc_snap_vid;
    wire [15:0] sc_n_cpu, sc_n_vid;
    assign rd_diag = {sc_snap_cpu, sc_snap_vid,
                      d_full, d_rdy, d_low, d_high, sc_n_cpu, sc_n_vid};

    always @(posedge clk) begin
        if (init) begin
            st_age <= 8'hFF; st_m1 <= 1'b0; st_done <= 1'b1;
            lat_max <= 8'h00; lat_min <= 8'hFF; q_max <= 8'h00;
            sm_min <= 8'hFF; sd_min <= 8'hFF; om_min <= 8'hFF; od_min <= 8'hFF;
            late_m1 <= 16'd0; late_d <= 16'd0; n_rd <= 32'd0;
        end
        else begin
            if (~&st_age) st_age <= st_age + 8'd1;
            if (~old_oe & oe & ~we) begin
                st_age  <= 8'd0;
                st_m1   <= m1;
                st_done <= 1'b0;
                if (~&n_rd) n_rd <= n_rd + 32'd1;
            end
            else begin
                if (host_issue & ~st_done & (st_age > q_max)) q_max <= st_age;
                if ((rd_done != rd_done_q) & ~st_done) begin
                    st_done <= 1'b1;
                    if (st_age > lat_max) lat_max <= st_age;
                    if (st_age < lat_min) lat_min <= st_age;
                end
                if (old_oe & ~oe & ~we) begin
                    if (st_m1) begin
                        if (~st_done)                   sm_min <= 8'd0;
                        else if (since_done < sm_min)   sm_min <= since_done;
                        if (st_age < om_min)            om_min <= st_age;
                        if ((~st_done | (since_done < M1_MARGIN)) & ~&late_m1) late_m1 <= late_m1 + 16'd1;
                    end
                    else begin
                        if (~st_done)                   sd_min <= 8'd0;
                        else if (since_done < sd_min)   sd_min <= since_done;
                        if (st_age < od_min)            od_min <= st_age;
                        if ((~st_done | (since_done < LATE_MARGIN)) & ~&late_d) late_d <= late_d + 16'd1;
                    end
                end
            end
        end
    end

    // ======================================================================
    // chip 1 scheduler: CPU fifo (in order) > tape
    // ======================================================================
    localparam [1:0] E_IDLE = 2'd0, E_RDY = 2'd1, E_LOW = 2'd2, E_HIGH = 2'd3;
    reg [1:0]  est;
    reg        hst_q;
    reg        e_early;               // result already delivered from qvalid
    assign host_issue = hst_q;

    wire host_edge = (~old_oe & oe) | (~old_we & we);
    assign fast_take = (FAST_PATH != 0) & host_edge & (est == E_IDLE) &
                       ~cal_busy & ~m_hold & ~m_own & ~cpu_valid & p1_ready & ~p1_rd & ~p1_we;
    assign fast_we   = we;
    assign fast_addr = op_map(bank, addr);
    assign fast_din  = din;
    reg [31:0] eop;
    reg        e_tape;
    reg [15:0] etmo;
    reg        twr_pl;      // tape write ack pulse
    reg        e_ver;       // current op is the read-back of a verified write
    reg  [1:0] wv_sy;

    assign tape_wr_ack = twr_pl;

    always @(posedge clk) begin
        if (init) begin
            est <= E_IDLE;
            eop <= 32'd0;
            e_tape <= 1'b0;
            etmo <= 16'd0;
            cpu_rp <= 0;
            twr_pl <= 1'b0;
            e_ver <= 1'b0;
            e_early <= 1'b0;
            hst_q <= 1'b0;
            d_rdy <= 8'd0; d_low <= 8'd0; d_high <= 8'd0;
            wv_sy <= 2'b00;
            ver_bad <= 1'b0;
            ver_cnt <= 16'd0;
            rd_done <= 4'd0;
            ram_dout <= 8'hFF;
            tape_dout <= 8'h00;
            tape_rd_ack <= 1'b0;
            p1_rd <= 1'b0; p1_we <= 1'b0;
            p1_addr <= 23'd0; p1_wtbt <= 2'b00; p1_din <= 16'h00FF;
        end
        else begin
            twr_pl <= 1'b0;      // 1-cycle pulses by default
            hst_q  <= 1'b0;
            wv_sy <= {wv_sy[0], wverify};

            case (est)
                E_IDLE: if (~cal_busy & ~m_hold) begin
                    e_ver <= 1'b0;
                    e_early <= 1'b0;
                    if (fast_take) begin
                        // the controller got the strobe this cycle (port mux)
                        eop    <= {fast_we, fast_addr, fast_din};
                        e_tape <= 1'b0;
                        etmo   <= 16'd0;
                        hst_q  <= ~fast_we;
                        est    <= E_LOW;
                    end
                    else if (cpu_valid) begin
                        eop <= cpu_head;
                        e_tape <= 1'b0;
                        cpu_rp <= cpu_rp + 3'd1;
                        est <= E_RDY;
                    end
                    // tape rd/wr are levels held until the ack clears them,
                    // so waiting here for a free slot loses nothing
                    else if (tape_act & tape_ok) begin
                        eop    <= {tape_wr, {2'b11, tape_addr[20:0]}, tape_din};
                        e_tape <= 1'b1;
                        est <= E_RDY;
                    end
                end

                // wait idle, then present the request for one cycle
                E_RDY: if (~cal_busy) begin
                    if (p1_ready) begin
                        hst_q   <= ~eop[31] & ~e_tape & ~e_ver;
                        p1_rd   <= ~eop[31];
                        p1_we   <= eop[31];
                        p1_addr <= eop[30:8];
                        p1_wtbt <= 2'b00;
                        p1_din  <= {8'h00, eop[7:0]};
                        etmo    <= 16'd0;
                        est     <= E_LOW;
                    end
                    else if (etmo == OP_TMO) begin                 // stuck: drop op
                        est <= E_IDLE;
                        if (~&d_rdy) d_rdy <= d_rdy + 8'd1;
                        if (~eop[31] & ~e_tape & ~e_ver) rd_done <= rd_done + 4'd1;  // resync the deadline monitor
                    end
                    else etmo <= etmo + 16'd1;
                end

                // request caught: ready drops 1..2 cycles after the strobe
                E_LOW: begin
                    p1_rd <= 1'b0;
                    p1_we <= 1'b0;
                    if (~cal_busy) begin
                        if (!p1_ready) begin
                            etmo <= 16'd0;
                            est  <= E_HIGH;
                        end
                        else if (etmo == 16'd31) begin                 // strobe missed
                            est <= E_IDLE;
                            if (~&d_low) d_low <= d_low + 8'd1;
                            if (~eop[31] & ~e_tape & ~e_ver) rd_done <= rd_done + 4'd1;  // resync the deadline monitor
                        end
                        else etmo <= etmo + 16'd1;
                    end
                end

                // wait for the frame to finish and the result to assemble
                E_HIGH: if (~cal_busy) begin
                    if ((FAST_PATH != 0) & p1_qvalid & ~eop[31] & ~e_tape & ~e_ver & ~e_early) begin
                        ram_dout <= p1_qbyte;            // early result (byte read)
                        rd_done  <= rd_done + 4'd1;
                        e_early  <= 1'b1;
                    end
                    if (p1_ready) begin
                        if (e_tape) begin
                            tape_dout <= p1_dout[7:0];
                            if (eop[31]) twr_pl <= 1'b1;
                            else tape_rd_ack <= ~tape_rd_ack;
                        end
                        else if (e_ver) begin
                            if (p1_dout[7:0] != eop[7:0]) ver_bad <= 1'b1;
                            if (~&ver_cnt) ver_cnt <= ver_cnt + 16'd1;
                        end
                        else if (!eop[31] & ~e_early) begin
                            ram_dout <= p1_dout[7:0];
                            rd_done <= rd_done + 4'd1;
                        end
                        etmo <= 16'd0;
                        if (~e_tape & ~e_ver & eop[31] & wv_sy[1] & (cpu_cnt < 3'd2)) begin
                            // loader write done: read the same byte back
                            // (skipped while the fifo backs up, so a burst
                            // such as snapshot RLE never overflows it)
                            e_ver <= 1'b1;
                            eop[31] <= 1'b0;
                            est <= E_RDY;
                        end
                        else begin
                            e_ver <= 1'b0;
                            est <= E_IDLE;
                        end
                    end
                    else if (etmo == OP_TMO) begin                 // frame lost: drop
                        est <= E_IDLE;
                        if (~&d_high) d_high <= d_high + 8'd1;
                        if (~eop[31] & ~e_tape & ~e_ver & ~e_early) rd_done <= rd_done + 4'd1;  // resync the deadline monitor
                    end
                    else etmo <= etmo + 16'd1;
                end

                default: est <= E_IDLE;
            endcase
        end
    end

    // read capture (see the stats block); after the chip 1 engine regs
    wire [15:0] ctx_now = {est, cpu_cnt, fast_take, m_hold, m_own, cal_busy,
                           tape_act, e_tape, p1_ready, eop[31], e_ver,
                           rd_issued != rd_done, m1};
    wire        rd_late_now = ~st_done | (since_done < (st_m1 ? M1_MARGIN : LATE_MARGIN));

    always @(posedge clk) begin
        if (init) begin
            st_ctx <= 16'd0; st_addr <= 16'd0; st_q <= 8'hFF; st_lat <= 8'hFF;
            snap_slow <= 64'd0; snap_m1 <= 64'd0; got_slow <= 1'b0; got_m1 <= 1'b0;
            n_slow <= 16'd0; n_never <= 16'd0;
        end
        else if (~old_oe & oe & ~we) begin
            st_ctx  <= ctx_now;
            st_addr <= addr[15:0];
            st_q    <= 8'hFF;
            st_lat  <= 8'hFF;
        end
        else begin
            if (host_issue & ~st_done & (&st_q)) st_q <= st_age;
            if ((rd_done != rd_done_q) & ~st_done) st_lat <= st_age;
            if (old_oe & ~oe & ~we) begin
                if ((&st_q) | (st_q > 8'd4)) begin
                    if (~&n_slow) n_slow <= n_slow + 16'd1;
                    if (~got_slow) begin
                        got_slow  <= 1'b1;
                        snap_slow <= {st_ctx, st_addr, st_q, st_lat, n_rd[15:0]};
                    end
                end
                if (&st_q & ~&n_never) n_never <= n_never + 16'd1;
                if (st_m1 & rd_late_now & ~got_m1) begin
                    got_m1  <= 1'b1;
                    snap_m1 <= {st_ctx, st_addr, st_q, st_lat, n_rd[15:0]};
                end
            end
        end
    end

    // ======================================================================
    // chip 2 scheduler: mirror writes (fifo) + video 16-bit word reads
    // ======================================================================
    reg [1:0]  est2;
    reg [33:0] eop2;
    reg [15:0] etmo2;

    // ---- video word tracking ----
    wire [22:0] vram_live = vram_addr;
    reg  [22:0] vram_out_addr;
    reg  [15:0] vram_buf;
    reg         vram_valid;
    reg         vram_dirty;
    reg         vram_inflight;

    assign vram_dout = vram_buf;
    // a fresh fetch is wanted when the live address moved off the buffered
    // word, the buffer is empty, or a mirrored write changed the displayed
    // word
    wire vram_miss = (vram_live != vram_out_addr) | ~vram_valid | vram_dirty;

    always @(posedge clk) begin
        if (init) begin
            est2 <= E_IDLE;
            eop2 <= 34'd0;
            etmo2 <= 16'd0;
            v_rp <= 0;
            p2_rd <= 1'b0; p2_we <= 1'b0;
            p2_addr <= 23'd0; p2_wtbt <= 2'b00; p2_din <= 16'hFFFF;
            vram_out_addr <= 23'h7FFFFF;
            vram_buf <= 16'h0;
            vram_valid <= 1'b0;
            vram_dirty <= 1'b0;
            vram_inflight <= 1'b0;
        end
        else begin
            case (est2)
                E_IDLE: if (~cal_busy & ~m_hold) begin
                    if (v_valid) begin
                        eop2 <= v_head;
                        v_rp <= v_rp + 3'd1;
                        est2 <= E_RDY;
                    end
                    else if (vram_miss & ~vram_inflight & ~v_full
                             & (vram_addr[22:16] == 7'd2)) begin
                        eop2 <= {1'b0, 1'b1, 1'b0, 8'h00, {2'b00, vram_live[20:0]}};
                        vram_inflight <= 1'b1;
                        est2 <= E_RDY;
                    end
                end

                E_RDY: if (~cal_busy) begin
                    if (p2_ready) begin
                        p2_rd   <= eop2[32];
                        p2_we   <= eop2[31];
                        // video = word read; mirror = 8-bit write
                        p2_wtbt <= eop2[32] ? 2'b11 : 2'b00;
                        p2_addr <= eop2[22:0];
                        p2_din  <= {8'h00, eop2[30:23]};
                        etmo2   <= 16'd0;
                        est2    <= E_LOW;
                    end
                    else if (etmo2 == OP_TMO) est2 <= E_IDLE; // stuck: drop op
                    else etmo2 <= etmo2 + 16'd1;
                end

                E_LOW: begin
                    p2_rd <= 1'b0;
                    p2_we <= 1'b0;
                    if (~cal_busy) begin
                        if (!p2_ready) begin
                            etmo2 <= 16'd0;
                            est2  <= E_HIGH;
                        end
                        else if (etmo2 == 16'd31) est2 <= E_IDLE; // missed
                        else etmo2 <= etmo2 + 16'd1;
                    end
                end

                E_HIGH: if (~cal_busy) begin
                    if (p2_ready) begin
                        if (eop2[32]) begin
                            // video word read landed
                            vram_out_addr <= eop2[22:0];
                            vram_buf      <= p2_dout;
                            vram_valid    <= 1'b1;
                            vram_dirty    <= 1'b0;
                            vram_inflight <= 1'b0;
                        end
                        else if (eop2[22:1] == vram_out_addr[22:1]) begin
                            // mirrored write on the displayed word
                            vram_dirty <= 1'b1;
                        end
                        etmo2 <= 16'd0;
                        est2  <= E_IDLE;
                    end
                    else if (etmo2 == OP_TMO) est2 <= E_IDLE; // frame lost
                    else etmo2 <= etmo2 + 16'd1;
                end

                default: est2 <= E_IDLE;
            endcase
        end
    end

    // ======================================================================
    // shadow check (diagnostics): a BRAM copy of the base 64K window, written on
    // every host write captured for it (the same edge that feeds the chip-2
    // mirror). Compared with (1) every CPU read of the window when its result
    // lands in ram_dout, (2) every chip-2 video word when it lands in vram_buf.
    // Bytes never written since load are skipped (valid bits; BRAM powers up 0).
    // snap_cpu = first CPU mismatch {addr16, want, got, ctx8, 00, n_rd[15:0]},
    //   ctx8 = {m1, est(2), cpu_cnt(3), tape op running, engine op is a write}
    // snap_vid = first video mismatch {byte addr16, want_e, got_e, want_o, got_o, n_vchk16}
    // ======================================================================
    reg  [7:0]  sh   [0:65535];
    reg  [7:0]  shE  [0:32767];
    reg  [7:0]  shO  [0:32767];
    reg         sv   [0:65535];
    reg         svE  [0:32767];
    reg         svO  [0:32767];
    wire        sh_we   = ~old_we & we & (addr[22:16] == 7'd2);
    wire [15:0] sh_wa   = addr[15:0];
    always @(posedge clk) if (sh_we) begin sh[sh_wa] <= din; sv[sh_wa] <= 1'b1; end
    always @(posedge clk) if (sh_we & ~sh_wa[0]) begin shE[sh_wa[15:1]] <= din; svE[sh_wa[15:1]] <= 1'b1; end
    always @(posedge clk) if (sh_we &  sh_wa[0]) begin shO[sh_wa[15:1]] <= din; svO[sh_wa[15:1]] <= 1'b1; end

    reg  [15:0] sc_addr;
    reg         sc_pend, sc_m1;
    reg  [7:0]  sc_ctx;
    reg  [7:0]  sh_q, shE_q, shO_q;
    reg         sv_q, svE_q, svO_q;
    always @(posedge clk) begin
        sh_q  <= sh[sc_addr];         sv_q  <= sv[sc_addr];
        shE_q <= shE[eop2[15:1]];     svE_q <= svE[eop2[15:1]];
        shO_q <= shO[eop2[15:1]];     svO_q <= svO[eop2[15:1]];
    end

    reg  [63:0] snap_cpu, snap_vid;
    reg         got_cpu, got_vid;
    reg  [15:0] n_cmis, n_vmis, n_vchk;
    reg         v_wr_seen;              // a base write was captured during this video op
    assign sc_snap_cpu = snap_cpu;
    assign sc_snap_vid = snap_vid;
    assign sc_n_cpu = n_cmis;
    assign sc_n_vid = n_vmis;

    always @(posedge clk) begin
        if (init) begin
            sc_pend <= 1'b0; sc_addr <= 16'd0; sc_m1 <= 1'b0; sc_ctx <= 8'd0;
            snap_cpu <= 64'd0; snap_vid <= 64'd0; got_cpu <= 1'b0; got_vid <= 1'b0;
            n_cmis <= 16'd0; n_vmis <= 16'd0; n_vchk <= 16'd0; v_wr_seen <= 1'b0;
        end
        else begin
            // (1) CPU reads of the base window
            if (~old_oe & oe & ~we) begin
                sc_addr <= addr[15:0];
                sc_m1   <= m1;
                sc_ctx  <= {m1, est, cpu_cnt, e_tape & (est != E_IDLE), eop[31]};
                // only when no earlier read is outstanding, so the next result is this one
                sc_pend <= (addr[22:16] == 7'd2) & (rd_issued == rd_done);
            end
            else if ((rd_done != rd_done_q) & sc_pend) begin
                sc_pend <= 1'b0;
                if (sv_q & (ram_dout != sh_q)) begin
                    if (~&n_cmis) n_cmis <= n_cmis + 16'd1;
                    if (~got_cpu) begin
                        got_cpu  <= 1'b1;
                        snap_cpu <= {sc_addr, sh_q, ram_dout, sc_ctx, 8'h00, n_rd[15:0]};
                    end
                end
            end

            // (2) video words from chip 2
            if (est2 == E_IDLE) v_wr_seen <= 1'b0;
            else if (sh_we) v_wr_seen <= 1'b1;
            if ((est2 == E_HIGH) & ~cal_busy & p2_ready & eop2[32] & ~v_wr_seen) begin
                if (~&n_vchk) n_vchk <= n_vchk + 16'd1;
                if ((svE_q & (p2_dout[7:0] != shE_q)) | (svO_q & (p2_dout[15:8] != shO_q))) begin
                    if (~&n_vmis) n_vmis <= n_vmis + 16'd1;
                    if (~got_vid) begin
                        got_vid  <= 1'b1;
                        snap_vid <= {eop2[15:1], 1'b0, shE_q, p2_dout[7:0], shO_q, p2_dout[15:8], n_vchk};
                    end
                end
            end
        end
    end

    // ======================================================================
    // maintenance: boot-time clear + self-check, self-check on chk_req
    // ======================================================================
    // Owns the controller ports (m_own) only with both engines idle: m_hold
    // stops the engines from starting new work (their E_IDLE), then the FSM
    // waits for E_IDLE on both and takes the ports. Host requests arriving
    // meanwhile queue in the fifos (4 deep); at boot the core is in reset and
    // the loader is held by ioctl_wait (cal_done), on chk_req the core is in
    // reset, so nothing can overflow in practice.
    localparam [2:0] M_CAL = 3'd0, M_GRAB = 3'd1, M_CLR = 3'd2, M_CHKW = 3'd3,
                     M_CHKR = 3'd4, M_IDLE = 3'd5;
    localparam [1:0] O_ISSUE = 2'd0, O_LOW = 2'd1, O_HIGH = 2'd2;
    reg  [2:0]  mst;
    reg  [1:0]  ost;
    reg         op_busy;            // an op is being run by the op runner
    reg         op_rd, op_u1, op_u2;
    reg  [15:0] op_tmo;
    reg  [1:0]  clr_bank;
    reg  [20:0] clr_a;
    reg  [7:0]  chk_i;
    reg         chk_bad;
    reg  [2:0]  req_sy;
    reg         req_pend;

    wire [22:0] chk_base = CAL_BASE + 23'h100;
    function automatic [22:0] chk_off(input [7:0] i);
        chk_off = (i < 8'd64) ? {14'd0, i, 1'b0} : (23'h100 << (i - 8'd64));
    endfunction
    // pattern: every bit toggles between neighbours, changes every run
    function automatic [15:0] chk_pat(input [7:0] i, input [7:0] run);
        chk_pat = (16'hA55A ^ {i, ~i} ^ {run, run}) ^ {16{i[0]}};
    endfunction

    wire engines_idle = (est == E_IDLE) & (est2 == E_IDLE);
    assign chk_busy = m_hold | req_pend | (req_sy[1] & ~req_sy[2]);

    always @(posedge clk) begin
        if (init) begin
            mst <= M_CAL; ost <= O_ISSUE; op_busy <= 1'b0;
            m_own <= 1'b0; m_hold <= 1'b1; m_boot_done <= 1'b0;
            m_rd1 <= 1'b0; m_we1 <= 1'b0; m_rd2 <= 1'b0; m_we2 <= 1'b0;
            m_addr1 <= 23'd0; m_addr2 <= 23'd0; m_din <= 16'h0;
            op_rd <= 1'b0; op_u1 <= 1'b0; op_u2 <= 1'b0; op_tmo <= 16'd0;
            clr_bank <= 2'd0; clr_a <= CLR_LO; chk_i <= 8'd0; chk_bad <= 1'b0;
            chk_fail <= 1'b0; chk_last <= 1'b0; chk_runs <= 8'd0;
            req_sy <= 3'b000; req_pend <= 1'b0;
        end else begin
            req_sy <= {req_sy[1:0], chk_req};
            if (req_sy[1] & ~req_sy[2]) req_pend <= 1'b1;

            m_rd1 <= 1'b0; m_we1 <= 1'b0; m_rd2 <= 1'b0; m_we2 <= 1'b0;

            // ---- op runner: one word op on chip 1 and/or chip 2 in lockstep
            if (op_busy) begin
                case (ost)
                    O_ISSUE: if ((p1_ready | ~op_u1) & (p2_ready | ~op_u2)) begin
                        m_rd1 <= op_u1 & op_rd;  m_we1 <= op_u1 & ~op_rd;
                        m_rd2 <= op_u2 & op_rd;  m_we2 <= op_u2 & ~op_rd;
                        op_tmo <= 16'd0;
                        ost <= O_LOW;
                    end
                    O_LOW: begin
                        op_tmo <= op_tmo + 16'd1;
                        if (((~p1_ready | ~op_u1) & (~p2_ready | ~op_u2)) | (op_tmo == 16'd31)) begin
                            op_tmo <= 16'd0;
                            ost <= O_HIGH;
                        end
                    end
                    O_HIGH: begin
                        op_tmo <= op_tmo + 16'd1;
                        if (((p1_ready | ~op_u1) & (p2_ready | ~op_u2)) | (op_tmo == OP_TMO)) begin
                            if (op_rd) begin
                                if (op_u1 & (p1_dout != chk_pat(chk_i, chk_runs))) chk_bad <= 1'b1;
                                if (op_u2 & (p2_dout != chk_pat(chk_i, chk_runs))) chk_bad <= 1'b1;
                            end
                            if (op_tmo == OP_TMO) chk_bad <= 1'b1;
                            op_busy <= 1'b0;
                            ost <= O_ISSUE;
                        end
                    end
                    default: ost <= O_ISSUE;
                endcase
            end
            else begin
                case (mst)
                    // engines held off until calibration passed for good
                    M_CAL: if (cal_pass) begin
                        mst <= M_GRAB;
                    end

                    M_GRAB: begin
                        m_hold <= 1'b1;
                        if (m_hold & engines_idle & ~cal_own) begin
                            m_own <= 1'b1;
                            clr_bank <= 2'd0; clr_a <= CLR_LO;
                            chk_i <= 8'd0; chk_bad <= 1'b0;
                            mst <= (CLR_EN & ~m_boot_done) ? M_CLR : M_CHKW;
                        end
                    end

                    M_CLR: begin
                        // chip 1 word at {bank, clr_a}; chip 2 shadow alongside
                        // while in bank 0 below CLR2_HI (same mapped address)
                        m_addr1 <= {clr_bank, clr_a};
                        m_addr2 <= {2'b00, clr_a};
                        m_din <= 16'h0000;
                        op_rd <= 1'b0; op_u1 <= 1'b1;
                        op_u2 <= (clr_bank == 2'd0) & (clr_a < CLR2_HI);
                        op_busy <= 1'b1;
                        if (clr_a + 21'd2 >= CLR_HI) begin
                            clr_a <= CLR_LO;
                            if (clr_bank == CLR_BANKS - 1) mst <= M_CHKW;
                            else clr_bank <= clr_bank + 2'd1;
                        end else clr_a <= clr_a + 21'd2;
                    end

                    M_CHKW: begin
                        m_addr1 <= chk_base + chk_off(chk_i);
                        m_addr2 <= chk_base + chk_off(chk_i);
                        m_din <= chk_pat(chk_i, chk_runs);
                        op_rd <= 1'b0; op_u1 <= 1'b1; op_u2 <= 1'b1;
                        op_busy <= 1'b1;
                        if (chk_i == CHK_WORDS - 1) begin chk_i <= 8'd0; mst <= M_CHKR; end
                        else chk_i <= chk_i + 8'd1;
                    end

                    // chk_i advances once the compare of this word is done
                    M_CHKR: begin
                        if (op_rd & op_u1) begin          // a read just completed
                            op_rd <= 1'b0; op_u1 <= 1'b0; op_u2 <= 1'b0;
                            if (chk_i == CHK_WORDS - 1) begin
                                chk_fail <= chk_fail | chk_bad;
                                chk_last <= chk_bad;
                                chk_runs <= chk_runs + 8'd1;
                                m_boot_done <= 1'b1;
                                m_own <= 1'b0; m_hold <= 1'b0;
                                req_pend <= 1'b0;
                                mst <= M_IDLE;
                            end else chk_i <= chk_i + 8'd1;
                        end else begin
                            m_addr1 <= chk_base + chk_off(chk_i);
                            m_addr2 <= chk_base + chk_off(chk_i);
                            op_rd <= 1'b1; op_u1 <= 1'b1; op_u2 <= 1'b1;
                            op_busy <= 1'b1;
                        end
                    end

                    M_IDLE: if (req_pend) begin
                        req_pend <= 1'b0;
                        m_hold <= 1'b1;
                        mst <= M_GRAB;
                    end

                    default: mst <= M_IDLE;
                endcase
            end
        end
    end

endmodule
