// File        : phy_check_tb.sv
// Description : Top of the stand-alone check of the mipirxphy D-PHY RX model on Xcelium. The model
//               runs in SystemC inside csi2rx_phy_harness; this module drives the pad controls and
//               the PHY control inputs and checks the PPI, with the same sequence and pass criteria
//               as phy_check_main.cpp: power-up, reset release, Stop State, continuous HS clock, HS
//               bursts on the enabled data lanes, byte comparison per burst. Line timing follows
//               the global operation timing of D-PHY v1.1.
// Run         : xrun_check.sh sv. Plusargs: +RATE=<Mb/s> +HSFREQ=<hex code> +LANES=<1|2|4>
//               +BYTES=<n> +BURSTS=<n> +ENABLE_AFTER_RESET +CLOCK_LEAD_US=<us> +MAX_US=<us>
//               +SEED=<n> +NO_SYSTEM_REGS (keep the PHY test registers at reset)
//               +WALL_FILE=<file> (wall-clock marks, for the speed figures).
//               The last line is "phy_check_tb PASS" or "phy_check_tb FAIL".
`timescale 1ns/1fs

module phy_check_tb;

  // Pad drive kinds, as decoded by the harness.
  localparam logic [1:0] DRV_LP = 2'd1;
  localparam logic [1:0] DRV_HS = 2'd2;

  // Leader of a data burst: sync sequence 00011101, sent LSB first.
  localparam logic [7:0] SYNC_BYTE = 8'hB8;

  // cfg_clk and the reference clock: 27 MHz.
  localparam realtime T_CFG_HALF = 18.518518;

  // Byte clock cycles that a period opened by a flag waits for rxactivehs to rise.
  localparam int PRE_ACTIVE_CYCLES = 4;

  // PHY test register written before the PHY leaves shutdown, as the SoC does in the integrated
  // design: RDWR_RX_SYS_8 (0x009) = 0x11 sets noalign_error, so that errsotsynchs_x reports only
  // the SoT synchronisation of lane x, the per-lane meaning used by the controller; the other
  // fields keep their reset values. +NO_SYSTEM_REGS keeps the reset value 0x01.
  localparam logic [11:0] REG_RX_SYS_8     = 12'h009;
  localparam logic [7:0]  RX_SYS_8_NOALIGN = 8'h11;

  typedef bit [7:0]  byte_q_t [$];
  typedef byte_q_t   lane_bytes_t [4];

  // One rxactivehs period of a data lane as seen on the PPI. Pulse counts are in rxbyteclkhs cycles;
  // a byte with X or Z bits is stored as 9'h100.
  typedef struct {
    real      start_us;
    int       sync;
    int       errsot;
    int       errsotsync;
    bit [8:0] bytes [$];
  } ppi_period_t;

  // ---- run settings
  int          rate_mbps          = 1500;
  int          hsfreq             = -1;
  int          lanes              = 4;
  int          n_bytes            = 32;
  int          n_bursts           = 2;
  bit          enable_after_reset = 1'b0;
  real         clock_lead_us      = 1.0;     // from rxclkactivehs high to the first burst
  real         max_us             = 3000.0;
  int unsigned seed               = 1;
  string       wall_file          = "";
  realtime     ui;
  realtime     clock_t0;
  event        start_clock;

  // ---- harness inputs
  logic [3:0]  clk_pad;
  logic [15:0] dat_pad;
  logic        cfg_clk;
  wire         ref_clk = cfg_clk;
  logic        rstz, shutdownz, enableclk;
  logic [3:0]  enable, forcerxmode;
  logic [6:0]  hsfreqrange;
  logic [7:0]  cfgclkfreqrange;
  logic        testclk, testclr, testen;
  logic [7:0]  testdin;

  // ---- harness outputs; the vectors carry one bit per lane
  wire [7:0]   testdout;
  wire         rxbyteclkhs, rxclkactivehs, rxulpsclknot, stopstateclk, ulpsactivenotclk, rxskewcalhs;
  wire [7:0]   rxdatahs_0, rxdatahs_1, rxdatahs_2, rxdatahs_3;
  wire [3:0]   rxvalidhs, rxactivehs, rxsynchs, errsoths, errsotsynchs, stopstatedata, ulpsactivenot;
  wire [3:0]   rxclkesc, rxvalidesc, rxlpdtesc, rxulpsesc, erresc, errsyncesc, errcontrol;
  wire [7:0]   rxdataesc_0, rxdataesc_1, rxdataesc_2, rxdataesc_3;
  wire [3:0]   rxtriggeresc_0, rxtriggeresc_1, rxtriggeresc_2, rxtriggeresc_3;
  wire [3:0]   state_main;

  // ---- run results
  lane_bytes_t sent [$];
  ppi_period_t seen [4][$];
  bit [3:0]    active_prev;
  bit [3:0]    period_open;         // flags and bytes go to the last period of the lane
  bit [3:0]    period_seen_active;  // the open period has seen rxactivehs high
  int          pre_cycles [4];      // samples since a flag opened the period before rxactivehs rose
  bit          skewcal_prev;
  int          skewcal_pulses;
  bit          startup_ok;
  real         startup_us;
  bit [7:0]    tx_bytes [4][$];
  bit          tx_bits  [4][$];

  csi2rx_phy_harness u_phy (
    .clk_pad          (clk_pad),
    .dat_pad          (dat_pad),
    .cfg_clk          (cfg_clk),
    .ref_clk          (ref_clk),
    .rstz             (rstz),
    .shutdownz        (shutdownz),
    .enableclk        (enableclk),
    .enable           (enable),
    .forcerxmode      (forcerxmode),
    .hsfreqrange      (hsfreqrange),
    .cfgclkfreqrange  (cfgclkfreqrange),
    .testclk          (testclk),
    .testclr          (testclr),
    .testen           (testen),
    .testdin          (testdin),
    .testdout         (testdout),
    .rxbyteclkhs      (rxbyteclkhs),
    .rxclkactivehs    (rxclkactivehs),
    .rxulpsclknot     (rxulpsclknot),
    .stopstateclk     (stopstateclk),
    .ulpsactivenotclk (ulpsactivenotclk),
    .rxskewcalhs      (rxskewcalhs),
    .rxdatahs_0       (rxdatahs_0),
    .rxdatahs_1       (rxdatahs_1),
    .rxdatahs_2       (rxdatahs_2),
    .rxdatahs_3       (rxdatahs_3),
    .rxvalidhs_0      (rxvalidhs[0]),
    .rxvalidhs_1      (rxvalidhs[1]),
    .rxvalidhs_2      (rxvalidhs[2]),
    .rxvalidhs_3      (rxvalidhs[3]),
    .rxactivehs_0     (rxactivehs[0]),
    .rxactivehs_1     (rxactivehs[1]),
    .rxactivehs_2     (rxactivehs[2]),
    .rxactivehs_3     (rxactivehs[3]),
    .rxsynchs_0       (rxsynchs[0]),
    .rxsynchs_1       (rxsynchs[1]),
    .rxsynchs_2       (rxsynchs[2]),
    .rxsynchs_3       (rxsynchs[3]),
    .errsoths_0       (errsoths[0]),
    .errsoths_1       (errsoths[1]),
    .errsoths_2       (errsoths[2]),
    .errsoths_3       (errsoths[3]),
    .errsotsynchs_0   (errsotsynchs[0]),
    .errsotsynchs_1   (errsotsynchs[1]),
    .errsotsynchs_2   (errsotsynchs[2]),
    .errsotsynchs_3   (errsotsynchs[3]),
    .stopstatedata_0  (stopstatedata[0]),
    .stopstatedata_1  (stopstatedata[1]),
    .stopstatedata_2  (stopstatedata[2]),
    .stopstatedata_3  (stopstatedata[3]),
    .ulpsactivenot_0  (ulpsactivenot[0]),
    .ulpsactivenot_1  (ulpsactivenot[1]),
    .ulpsactivenot_2  (ulpsactivenot[2]),
    .ulpsactivenot_3  (ulpsactivenot[3]),
    .rxclkesc_0       (rxclkesc[0]),
    .rxclkesc_1       (rxclkesc[1]),
    .rxclkesc_2       (rxclkesc[2]),
    .rxclkesc_3       (rxclkesc[3]),
    .rxdataesc_0      (rxdataesc_0),
    .rxdataesc_1      (rxdataesc_1),
    .rxdataesc_2      (rxdataesc_2),
    .rxdataesc_3      (rxdataesc_3),
    .rxvalidesc_0     (rxvalidesc[0]),
    .rxvalidesc_1     (rxvalidesc[1]),
    .rxvalidesc_2     (rxvalidesc[2]),
    .rxvalidesc_3     (rxvalidesc[3]),
    .rxlpdtesc_0      (rxlpdtesc[0]),
    .rxlpdtesc_1      (rxlpdtesc[1]),
    .rxlpdtesc_2      (rxlpdtesc[2]),
    .rxlpdtesc_3      (rxlpdtesc[3]),
    .rxulpsesc_0      (rxulpsesc[0]),
    .rxulpsesc_1      (rxulpsesc[1]),
    .rxulpsesc_2      (rxulpsesc[2]),
    .rxulpsesc_3      (rxulpsesc[3]),
    .rxtriggeresc_0   (rxtriggeresc_0),
    .rxtriggeresc_1   (rxtriggeresc_1),
    .rxtriggeresc_2   (rxtriggeresc_2),
    .rxtriggeresc_3   (rxtriggeresc_3),
    .erresc_0         (erresc[0]),
    .erresc_1         (erresc[1]),
    .erresc_2         (erresc[2]),
    .erresc_3         (erresc[3]),
    .errsyncesc_0     (errsyncesc[0]),
    .errsyncesc_1     (errsyncesc[1]),
    .errsyncesc_2     (errsyncesc[2]),
    .errsyncesc_3     (errsyncesc[3]),
    .errcontrol_0     (errcontrol[0]),
    .errcontrol_1     (errcontrol[1]),
    .errcontrol_2     (errcontrol[2]),
    .errcontrol_3     (errcontrol[3]),
    .state_main       (state_main)
  );

  // ------------------------------------------------------------------------------------------
  // Helpers
  // ------------------------------------------------------------------------------------------

  function automatic real now_us();
    return $realtime / 1000.0;
  endfunction

  // hsfreqrange codes of the PHY for the line rates used by the testbench (Mb/s).
  function automatic int hsfreq_for_rate(int mbps);
    case (mbps)
      500:     return 'h26;
      1000:    return 'h0A;
      1500:    return 'h2C;
      1800:    return 'h0E;
      2000:    return 'h0F;
      default: return -1;
    endcase
  endfunction

  function automatic logic [7:0] lane_byte(int x);
    case (x)
      0:       return rxdatahs_0;
      1:       return rxdatahs_1;
      2:       return rxdatahs_2;
      default: return rxdatahs_3;
    endcase
  endfunction

  // Appends a wall-clock time stamp to WALL_FILE.
  function automatic void wall_mark(string tag);
    if (wall_file != "")
      void'($system($sformatf("echo %s $(date +%%s.%%N) >> %s", tag, wall_file)));
  endfunction

  // ------------------------------------------------------------------------------------------
  // Lane drive
  // ------------------------------------------------------------------------------------------

  // Pad pair control {drv[1:0], n, p}, as decoded by the harness.
  function automatic logic [3:0] pad_ctrl(logic [1:0] drv, logic p, logic n);
    return {drv, n, p};
  endfunction

  function automatic void set_clk_lane(logic [1:0] drv, logic p, logic n);
    clk_pad = pad_ctrl(drv, p, n);
  endfunction

  // Same line state on every data lane selected by mask; the other lanes stay in LP-11.
  function automatic void set_data_lanes(logic [3:0] mask, logic [1:0] drv, logic [3:0] p, logic [3:0] n);
    logic [15:0] v;
    for (int x = 0; x < 4; x++)
      v[4*x +: 4] = mask[x] ? pad_ctrl(drv, p[x], n[x]) : pad_ctrl(DRV_LP, 1'b1, 1'b1);
    dat_pad = v;
  endfunction

  function automatic void data_lp(logic [3:0] mask, logic p, logic n);
    set_data_lanes(mask, DRV_LP, {4{p}}, {4{n}});
  endfunction

  // Waits for the next data bit boundary, half a UI after a clock edge.
  task automatic align_to_bit();
    realtime t, half, next;
    t    = $realtime - clock_t0;
    half = ui / 2.0;
    if (t <= half) next = half;
    else           next = $ceil((t - half) / ui) * ui + half;
    #(next - t);
  endtask

  // HS-0 leader, the bits of tx_bits per lane, trail. A data burst and a skew calibration burst
  // differ only in their bits.
  task automatic hs_sequence(logic [3:0] mask);
    int         n_zero, n_trail;
    bit         last;
    logic [3:0] p, n;
    data_lp(mask, 1'b0, 1'b1);                       // LP-01
    #100;                                            // T_LPX
    data_lp(mask, 1'b0, 1'b0);                       // LP-00
    #(60.0 + 5.0 * ui);                              // T_HS-PREPARE
    align_to_bit();
    n_zero  = int'($floor(200.0 / ui)) + 1;          // T_HS-ZERO
    n_trail = int'($floor(80.0 / ui)) + 1;           // T_HS-TRAIL
    for (int x = 0; x < 4; x++) begin
      bit seq [$];
      repeat (n_zero) seq.push_back(1'b0);
      for (int i = 0; i < tx_bits[x].size(); i++) seq.push_back(tx_bits[x][i]);
      last = seq[$];
      repeat (n_trail) seq.push_back(!last);
      tx_bits[x] = seq;
    end
    for (int i = 0; i < tx_bits[0].size(); i++) begin
      for (int x = 0; x < 4; x++) begin
        p[x] = tx_bits[x][i];
        n[x] = !tx_bits[x][i];
      end
      set_data_lanes(mask, DRV_HS, p, n);
      #(ui);
    end
    data_lp(mask, 1'b1, 1'b1);                       // LP-11
    #200;                                            // T_HS-EXIT
  endtask

  // Data burst: the sync sequence, then lane x carries tx_bytes[x], each byte LSB first.
  task automatic hs_burst(logic [3:0] mask);
    for (int x = 0; x < 4; x++) begin
      tx_bits[x] = {};
      for (int b = 0; b < 8; b++) tx_bits[x].push_back(SYNC_BYTE[b]);
      for (int i = 0; i < tx_bytes[x].size(); i++)
        for (int b = 0; b < 8; b++) tx_bits[x].push_back(tx_bytes[x][i][b]);
    end
    hs_sequence(mask);
  endtask

  // ------------------------------------------------------------------------------------------
  // Test interface
  // ------------------------------------------------------------------------------------------

  // Register write: a code is taken on a falling edge of testclk with testen high, data on a
  // rising edge with testen low. A 12-bit address is sent as code 8'h00, the address MSBs as
  // data, the address LSBs as code, then the register data.
  task automatic test_write(logic [11:0] addr, logic [7:0] data);
    testen  = 1'b1;
    testdin = 8'h00;
    testclk = 1'b1;
    #50;
    testclk = 1'b0;
    #50;
    testen  = 1'b0;
    testdin = {4'h0, addr[11:8]};
    testclk = 1'b1;
    #50;
    testen  = 1'b1;
    testdin = addr[7:0];
    testclk = 1'b0;
    #50;
    testen  = 1'b0;
    testdin = data;
    testclk = 1'b1;
    #50;
    testclk = 1'b0;
    #50;
    $display("[%10.3f us] test register 0x%03h <= 0x%02h", now_us(), addr, data);
  endtask

  // ------------------------------------------------------------------------------------------
  // Clocks and clock lane
  // ------------------------------------------------------------------------------------------

  initial begin
    cfg_clk = 1'b0;
    forever #(T_CFG_HALF) cfg_clk = ~cfg_clk;
  end

  // LP-11 until requested, then HS entry and a continuous DDR clock: each level lasts one UI.
  initial begin : clock_lane
    bit level;
    set_clk_lane(DRV_LP, 1'b1, 1'b1);
    @(start_clock);
    set_clk_lane(DRV_LP, 1'b0, 1'b1);                // LP-01, HS request
    #100;                                            // T_LPX
    set_clk_lane(DRV_LP, 1'b0, 1'b0);                // LP-00, bridge
    #60;                                             // T_CLK-PREPARE
    set_clk_lane(DRV_HS, 1'b0, 1'b1);                // HS-0
    #300;                                            // T_CLK-ZERO
    clock_t0 = $realtime;
    level    = 1'b1;
    forever begin
      set_clk_lane(DRV_HS, level, !level);
      #(ui);
      level = !level;
    end
  end

  // ------------------------------------------------------------------------------------------
  // Scenario
  // ------------------------------------------------------------------------------------------

  initial begin : scenario
    logic [3:0]  mask;
    int          code;
    int unsigned lfsr;
    longint      ui_fs;
    bit          clk_ok;
    real         deadline;

    void'($value$plusargs("RATE=%d", rate_mbps));
    void'($value$plusargs("HSFREQ=%h", hsfreq));
    void'($value$plusargs("LANES=%d", lanes));
    void'($value$plusargs("BYTES=%d", n_bytes));
    void'($value$plusargs("BURSTS=%d", n_bursts));
    void'($value$plusargs("CLOCK_LEAD_US=%f", clock_lead_us));
    void'($value$plusargs("MAX_US=%f", max_us));
    void'($value$plusargs("SEED=%d", seed));
    void'($value$plusargs("WALL_FILE=%s", wall_file));
    enable_after_reset = $test$plusargs("ENABLE_AFTER_RESET");
    code = (hsfreq >= 0) ? hsfreq : hsfreq_for_rate(rate_mbps);
    if (!(lanes inside {1, 2, 4}) || code < 0 || n_bytes <= 0 || n_bursts <= 0)
      $fatal(1, "invalid run settings: rate %0d Mb/s, hsfreqrange %0d, lanes %0d, bytes %0d, bursts %0d",
             rate_mbps, code, lanes, n_bytes, n_bursts);
    // UI rounded to 1 fs, as in phy_check_main.cpp.
    ui_fs = (64'd1000000000 + rate_mbps / 2) / rate_mbps;
    ui    = ui_fs / 1.0e6;
    mask  = 4'((1 << lanes) - 1);

    fork
      begin : watchdog
        #((max_us + 200.0) * 1000.0);
        $display("ERROR scenario did not finish");
        finish_run(1'b0);
      end
    join_none

    // Power-up state: PHY in reset and shut down, test registers cleared, all lanes in LP-11.
    rstz            = 1'b0;
    shutdownz       = 1'b0;
    testclr         = 1'b1;
    testclk         = 1'b0;
    testen          = 1'b0;
    testdin         = 8'h00;
    enableclk       = 1'b0;
    enable          = 4'h0;
    forcerxmode     = 4'h0;
    hsfreqrange     = code[6:0];
    cfgclkfreqrange = 8'((27 - 17) * 4);
    data_lp(4'hF, 1'b1, 1'b1);
    $display("[%10.3f us] config rate=%0d Mb/s hsfreqrange=0x%02h lanes=%0d ui=%.1f ps order=%s", now_us(),
             rate_mbps, code[6:0], lanes, ui * 1000.0,
             enable_after_reset ? "enable-after-reset" : "enable-before-reset");
    wall_mark("start");

    #1us;
    testclr = 1'b0;
    #200ns;
    if (!$test$plusargs("NO_SYSTEM_REGS")) test_write(REG_RX_SYS_8, RX_SYS_8_NOALIGN);
    if (!enable_after_reset) begin
      enableclk = 1'b1;
      enable    = mask;
    end
    #200ns;
    shutdownz = 1'b1;
    #200ns;
    rstz = 1'b1;
    $display("[%10.3f us] reset released", now_us());
    if (enable_after_reset) begin
      #1us;
      enableclk = 1'b1;
      enable    = mask;
      $display("[%10.3f us] lanes enabled", now_us());
    end

    deadline = now_us() + max_us;
    while (!(stopstateclk === 1'b1 && (stopstatedata & mask) === mask) && now_us() <= deadline) #100ns;
    startup_ok = (stopstateclk === 1'b1 && (stopstatedata & mask) === mask);
    startup_us = now_us();
    wall_mark("stop_state");
    $display("[%10.3f us] stop state %s", now_us(), startup_ok ? "reached" : "NOT reached");
    if (!startup_ok) finish_run(1'b1);

    -> start_clock;
    deadline = now_us() + 50.0;
    while (rxclkactivehs !== 1'b1 && now_us() <= deadline) #100ns;
    clk_ok = (rxclkactivehs === 1'b1);
    $display("[%10.3f us] rxclkactivehs %s", now_us(), clk_ok ? "high" : "NOT high");
    #(clock_lead_us * 1000.0);

    lfsr = (seed != 0) ? seed : 1;
    for (int b = 0; b < n_bursts; b++) begin
      lane_bytes_t burst;
      for (int x = 0; x < 4; x++) begin
        tx_bytes[x] = {};
        for (int i = 0; i < n_bytes; i++) begin
          lfsr = lfsr * 32'd1103515245 + 32'd12345;
          tx_bytes[x].push_back(lfsr[23:16]);
        end
        burst[x] = tx_bytes[x];
      end
      sent.push_back(burst);
      $display("[%10.3f us] burst %0d start", now_us(), b);
      hs_burst(mask);
      #2us;
    end
    finish_run(1'b1);
  end

  // ------------------------------------------------------------------------------------------
  // Monitors
  // ------------------------------------------------------------------------------------------

  function automatic void open_period(int x);
    ppi_period_t p;
    p.start_us   = now_us();
    p.sync       = 0;
    p.errsot     = 0;
    p.errsotsync = 0;
    seen[x].push_back(p);
    period_open[x] = 1'b1;
  endfunction

  // Samples the PPI on the rising edge of rxbyteclkhs, as the controller does. A period opens on a
  // rising edge of rxactivehs, or on a flag or byte while no period is open: the PHY can flag an
  // SoT error before rxactivehs rises, and a period opened that way takes over a rising edge of
  // rxactivehs within PRE_ACTIVE_CYCLES. A period closes after the sample where rxactivehs falls.
  always @(posedge rxbyteclkhs) begin : ppi_monitor
    bit skewcal, active, sync, esot, esync, valid;
    int k;
    skewcal = (rxskewcalhs === 1'b1);
    if (skewcal && !skewcal_prev) skewcal_pulses++;
    skewcal_prev = skewcal;
    for (int x = 0; x < 4; x++) begin
      active = (rxactivehs[x] === 1'b1);
      sync   = (rxsynchs[x] === 1'b1);
      esot   = (errsoths[x] === 1'b1);
      esync  = (errsotsynchs[x] === 1'b1);
      valid  = (rxvalidhs[x] === 1'b1);
      if (period_open[x] && !period_seen_active[x] && !active) begin
        pre_cycles[x]++;
        if (pre_cycles[x] > PRE_ACTIVE_CYCLES) period_open[x] = 1'b0;
      end
      if (active && !active_prev[x]) begin
        if (!period_open[x] || period_seen_active[x]) open_period(x);
        period_seen_active[x] = 1'b1;
      end else if (!active && !period_open[x] && (sync || esot || esync || valid)) begin
        open_period(x);
        period_seen_active[x] = 1'b0;
        pre_cycles[x]         = 0;
      end
      if (period_open[x]) begin
        k = seen[x].size() - 1;
        seen[x][k].sync       += sync;
        seen[x][k].errsot     += esot;
        seen[x][k].errsotsync += esync;
        if (valid) seen[x][k].bytes.push_back($isunknown(lane_byte(x)) ? 9'h100 : {1'b0, lane_byte(x)});
      end
      if (!active && active_prev[x]) period_open[x] = 1'b0;
      active_prev[x] = active;
    end
  end

  int status_lines;
  always @(state_main or stopstateclk or stopstatedata or rxclkactivehs or rxulpsclknot or ulpsactivenotclk) begin
    status_lines++;
    if (status_lines <= 200)
      $display("[%10.3f us] state_main=%b stopstateclk=%b stopstatedata=%b rxclkactivehs=%b rxulpsclknot=%b ulpsactivenotclk=%b",
               now_us(), state_main, stopstateclk, stopstatedata, rxclkactivehs, rxulpsclknot, ulpsactivenotclk);
  end

  // ------------------------------------------------------------------------------------------
  // Result
  // ------------------------------------------------------------------------------------------

  function automatic int report();
    int  errors = 0;
    real burst_start [][4];  // [burst][lane] start of the data period, -1 when not received
    real byte_us, first;
    string line;
    if (!startup_ok) begin
      $display("ERROR stop state not reached within %.0f us", max_us);
      return 1;
    end
    burst_start = new[n_bursts];
    foreach (burst_start[b, x]) burst_start[b][x] = -1.0;
    $display("rxskewcalhs pulses=%0d", skewcal_pulses);
    for (int x = 0; x < lanes; x++) begin
      int b = 0;  // next data burst expected on this lane
      for (int k = 0; k < seen[x].size(); k++) begin
        $display("lane %0d period %0d at %.3f us: bytes=%0d rxsynchs=%0d errsoths=%0d errsotsynchs=%0d", x, k,
                 seen[x][k].start_us, seen[x][k].bytes.size(), seen[x][k].sync, seen[x][k].errsot,
                 seen[x][k].errsotsync);
        // a skew calibration burst delivers no byte and no flag
        if (seen[x][k].bytes.size() == 0 && seen[x][k].sync == 0 && seen[x][k].errsot == 0 &&
            seen[x][k].errsotsync == 0)
          continue;
        if (b >= n_bursts) begin
          errors++;
          $display("ERROR lane %0d: period %0d carries data after the last burst", x, k);
          continue;
        end
        burst_start[b][x] = seen[x][k].start_us;
        if (seen[x][k].sync != 1 || seen[x][k].errsot != 0 || seen[x][k].errsotsync != 0) begin
          errors++;
          $display("ERROR lane %0d burst %0d: expected one rxsynchs pulse and no SoT error", x, b);
        end
        begin
          int first_bad = n_bytes;
          for (int i = 0; i < n_bytes; i++)
            if (i >= seen[x][k].bytes.size() || seen[x][k].bytes[i] != {1'b0, sent[b][x][i]}) begin
              first_bad = i;
              break;
            end
          if (first_bad != n_bytes) begin
            errors++;
            $display("ERROR lane %0d burst %0d: first mismatch at byte %0d (received %0d bytes)", x, b, first_bad,
                     seen[x][k].bytes.size());
          end else begin
            $display("lane %0d burst %0d: %0d bytes match, %0d extra after payload", x, b, n_bytes,
                     seen[x][k].bytes.size() - n_bytes);
          end
        end
        b++;
      end
      if (b != n_bursts) begin
        errors++;
        $display("ERROR lane %0d: %0d of %0d bursts received", x, b, n_bursts);
      end
    end
    // Start of each burst per lane, in byte clocks after the earliest lane; for information, the
    // controller absorbs this skew.
    byte_us = 8.0 * ui / 1000.0;
    for (int b = 0; b < n_bursts; b++) begin
      first = -1.0;
      for (int x = 0; x < lanes; x++)
        if (burst_start[b][x] >= 0.0 && (first < 0.0 || burst_start[b][x] < first)) first = burst_start[b][x];
      if (first < 0.0) continue;
      line = $sformatf("burst %0d start skew in byte clocks, lane 0..%0d:", b, lanes - 1);
      for (int x = 0; x < lanes; x++)
        if (burst_start[b][x] < 0.0) line = {line, " -"};
        else line = {line, $sformatf(" %0d", int'((burst_start[b][x] - first) / byte_us))};
      $display("%s", line);
    end
    return errors;
  endfunction

  function automatic void finish_run(bit done);
    int errors;
    wall_mark("end");
    $display("simulated %.1f us (start-up %.1f us)", now_us(), startup_us);
    errors = done ? report() : 1;
    if (errors != 0) $error("phy_check_tb: %0d check(s) failed", errors);
    $display("phy_check_tb %s", (errors == 0) ? "PASS" : "FAIL");
    $finish;
  endfunction

endmodule
