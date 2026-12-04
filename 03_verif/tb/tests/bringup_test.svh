// File        : bringup_test.svh
// Description : Bring-up of MAS 9.1 on +LANES lanes, then two frames of frame_w x FRAME_H on VC0
//               and step 14. The DMA path is left disabled (step 9 skipped) and TREADY stays
//               high. Plusargs: +DT=RAW10|RAW12 (default RAW10), +FRAME_W line length in pixels
//               (default 256; a multiple of 4 in RAW10, even in RAW12), +STREAM_FORMAT=0|1
//               (native or RAW16 on the stream, default 0). Besides the checks of the sequence
//               itself, the test checks between the steps:
//               - step 2: phy_core_rst pulse of at least PHY_RST_CYCLES cycles and 200 ns, with
//                 the PHY in POWERDWN at its end;
//               - step 5: cl_enable and dl_enable at the PPI;
//               - step 6: PHY_STATUS, LANE_STATUS, and the PPI levels: Stop State on the active
//                 lanes only, no ULPS, no burst, no SoT error, nothing unknown;
//               - before step 11: IRQ_STATUS.stop_state set by the rising cl_stopstate;
//                 after it: IRQ_STATUS 0 and csi2_irq low;
//               - step 13: PHY_STATUS with the clock in High-Speed mode, LANE_STATUS and
//                 LANE_ALIGN_STATUS idle, no interrupt flag;
//               - after the first Frame End: no capture reported yet, since in linear mode a
//                 capture ends at the next Frame Start;
//               - step 14, during the second frame: IRQ_STATUS holds frame_received only,
//                 csi2_irq high, FRAME_COUNT 1, FRAME_DROP_COUNT 0, VC0_IMAGE_INFO1/2 of the
//                 first frame;
//               - after the second frame: PACKET_COUNT, no ECC, CRC or lane abort count, no
//                 sticky error in CORE_STATUS and BUFFER_STATUS, lanes back in Stop State.
//               ppi_checker compares the PPI with every burst sent, and stream_sb the stream
//               output with both frames.

class bringup_test extends base_test;

  `uvm_component_utils(bringup_test)

  localparam int unsigned FRAME_H = 16;

  csi2rx_bringup_vseq vseq;
  int unsigned        frame_w       = 256;
  logic [5:0]         dt            = CSI2_DT_RAW10;
  bit                 stream_format = 1'b0;

  function new(string name, uvm_component parent);
    super.new(name, parent);
  endfunction

  function void build_phase(uvm_phase phase);
    string fmt = "RAW10";
    super.build_phase(phase);
    void'($value$plusargs("DT=%s", fmt));
    void'($value$plusargs("FRAME_W=%d", frame_w));
    void'($value$plusargs("STREAM_FORMAT=%d", stream_format));
    if (fmt == "RAW12")      dt = CSI2_DT_RAW12;
    else if (fmt != "RAW10") `uvm_fatal("CFG", $sformatf("DT=%s, expected RAW10 or RAW12", fmt))
    if (frame_w == 0 || frame_w > 8192 || frame_w % (dt == CSI2_DT_RAW10 ? 4 : 2) != 0)
      `uvm_fatal("CFG", $sformatf("FRAME_W=%0d: 1 to 8192 whole %s units", frame_w, fmt))
  endfunction

  // Payload bytes of a line.
  local function logic [15:0] word_count();
    return 16'(dt == CSI2_DT_RAW10 ? frame_w * 5 / 4 : frame_w * 3 / 2);
  endfunction

  virtual task test_body();
    wait (rst_checked);
    `uvm_info("BRINGUP", $sformatf("frames %s %0d x %0d, stream %s", dt == CSI2_DT_RAW10 ?
                                   "RAW10" : "RAW12", frame_w, FRAME_H,
                                   stream_format ? "RAW16" : "native"), UVM_LOW)
    vseq                 = csi2rx_bringup_vseq::type_id::create("bringup");
    vseq.env             = env;
    vseq.lanes           = lanes;
    vseq.expected_width  = 16'(frame_w);
    vseq.expected_height = 16'(FRAME_H);
    vseq.stream_format   = stream_format;
    vseq.dma_on          = 1'b0;

    run_steps(1, 1);
    fork
      check_phy_rst_pulse("dphy_rst_req");
      run_steps(2, 3);
    join
    check_rst_width();

    run_steps(4, 5);
    repeat (4) @(posedge clk_vif.lite_aclk);
    if (ppi_vif.cl_enable !== 1'b1 || ppi_vif.dl_enable !== vseq.lane_mask() ||
        ppi_vif.forcerxmode !== 4'b0)
      `uvm_error("BRINGUP", $sformatf("cl_enable %b dl_enable %b forcerxmode %b at the PPI",
                                      ppi_vif.cl_enable, ppi_vif.dl_enable, ppi_vif.forcerxmode))

    run_steps(6, 6);
    `uvm_info("BRINGUP", $sformatf("Stop State %0.1f us after the PHY reset",
                                   (vseq.t_stop_state - phy_rst_fall_t) / 1000.0), UVM_LOW)
    check_ppi("after Stop State", 1'b0);
    expect_reg(env.ral.phy_status, 32'h11, "after Stop State");
    expect_reg(env.ral.lane_status, stop_bits(vseq.lane_mask()), "after Stop State");

    run_steps(7, 10);
    begin
      uvm_reg_data_t v;
      read_reg(env.ral.irq_status, v);
      if (v[env.ral.irq_status.stop_state.get_lsb_pos()] !== 1'b1)
        `uvm_error("BRINGUP", $sformatf("IRQ_STATUS 0x%08h before step 11, stop_state not set", v))
    end
    run_steps(11, 11);
    expect_reg(env.ral.irq_status, 32'h0, "after step 11");
    check_irq_low("after step 11");

    run_steps(12, 13);
    #(1000.0);
    check_ppi("with the clock in HS mode", 1'b1);
    expect_reg(env.ral.phy_status, 32'h14, "with the clock in HS mode");
    expect_reg(env.ral.lane_status, stop_bits(vseq.lane_mask()), "with the clock in HS mode");
    expect_reg(env.ral.lane_align_status, 32'h0, "with the clock in HS mode");
    expect_reg(env.ral.irq_status, 32'h0, "with the clock in HS mode");
    check_irq_low("with the clock in HS mode");

    send_frame(16'd1);
    expect_reg(env.ral.irq_status, 32'h0, "after the first Frame End");
    expect_reg(env.ral.frame_count, 32'h0, "after the first Frame End");
    fork
      send_frame(16'd2);
      begin
        run_steps(14, 14);
        check_capture();
      end
    join
    #(2000.0);
    check_after_frames();
  endtask

  local task send_frame(logic [15:0] num);
    csi2_tx_frame_seq seq = csi2_tx_frame_seq::type_id::create("frame_seq");
    seq.frame_num = num;
    seq.dt        = dt;
    seq.width     = frame_w;
    seq.height    = FRAME_H;
    seq.start(env.csi2_tx.sqr);
  endtask

  local function logic [31:0] irq_bit(uvm_reg_field f);
    return 32'd1 << f.get_lsb_pos();
  endfunction

  // The first capture, read while the second frame is being received.
  local task check_capture();
    string when = "after the second Frame Start";
    expect_reg(env.ral.irq_status, irq_bit(env.ral.irq_status.frame_received), when);
    if (irq_vif.irq !== 1'b1) `uvm_error("BRINGUP", $sformatf("csi2_irq %b %s", irq_vif.irq, when))
    expect_reg(env.ral.frame_count, 32'd1, when);
    expect_reg(env.ral.frame_drop_count, 32'd0, when);
    expect_reg(env.ral.vc0_image_info1, {16'(FRAME_H), word_count()}, when);
    expect_reg(env.ral.vc0_image_info2, {26'd0, dt}, when);
  endtask

  local task check_after_frames();
    string         when = "after the second frame";
    uvm_reg_data_t v;
    expect_reg(env.ral.irq_status, irq_bit(env.ral.irq_status.frame_received), when);
    expect_reg(env.ral.frame_count, 32'd1, when);
    expect_reg(env.ral.frame_drop_count, 32'd0, when);
    expect_reg(env.ral.packet_count, 32'(2 * FRAME_H), when);
    expect_reg(env.ral.ecc_error_count, 32'd0, when);
    expect_reg(env.ral.crc_error_count, 32'd0, when);
    expect_reg(env.ral.lane_abort_count, 32'd0, when);
    expect_reg(env.ral.lane_status, stop_bits(vseq.lane_mask()), when);
    expect_reg(env.ral.lane_align_status, 32'h0, when);
    read_reg(env.ral.core_status, v);
    if (fld(env.ral.core_status.null_blank_seen, v) || fld(env.ral.core_status.dt_conflict, v) ||
        fld(env.ral.core_status.vc_unsupported_seen, v))
      `uvm_error("BRINGUP", $sformatf("CORE_STATUS 0x%08h %s: sticky error set", v, when))
    read_reg(env.ral.buffer_status, v);
    if (fld(env.ral.buffer_status.linebuf_overflow, v) ||
        fld(env.ral.buffer_status.sp_fifo_overflow, v) ||
        fld(env.ral.buffer_status.meta_overflow, v) || fld(env.ral.buffer_status.dma_overflow, v))
      `uvm_error("BRINGUP", $sformatf("BUFFER_STATUS 0x%08h %s: overflow set", v, when))
  endtask

  local function uvm_reg_data_t fld(uvm_reg_field f, uvm_reg_data_t v);
    return (v >> f.get_lsb_pos()) & ((64'd1 << f.get_n_bits()) - 1);
  endfunction

  local task run_steps(int unsigned first, int unsigned last);
    vseq.first_step = first;
    vseq.last_step  = last;
    vseq.start(null);
  endtask

  // MAS 9.1 step 2 asks for at least 200 ns. In PHY mode the PHY must be in POWERDWN at the end
  // of the pulse: its last POWERDWN sample on cfg_clk is at most two cfg_clk cycles before the
  // fall of phy_core_rst.
  local function void check_rst_width();
    real ns = phy_rst_cycles * 1000.0 / cfg.clk.lite_mhz;
    if (ns < 199.999)
      `uvm_error("BRINGUP", $sformatf("phy_core_rst pulse %0.1f ns, below 200 ns", ns))
    if (cfg.phy_mode && env.phy_ctrl.mon.t_powerdown < phy_rst_fall_t - 2000.0 / cfg.clk.cfg_mhz)
      `uvm_error("BRINGUP", $sformatf("PHY last in POWERDWN at %0.3f us, pulse ended at %0.3f us",
                                      env.phy_ctrl.mon.t_powerdown / 1000.0,
                                      phy_rst_fall_t / 1000.0))
  endfunction

  // PPI levels from the PHY: Stop State on the active lanes only, no ULPS, no burst, no SoT error.
  local function void check_ppi(string when, bit hs_clock);
    logic [3:0] act = vseq.lane_mask();
    string      bad = "";
    if (ppi_vif.cl_stopstate !== !hs_clock)      bad = {bad, " cl_stopstate"};
    if (ppi_vif.cl_rxclkactivehs !== hs_clock)   bad = {bad, " cl_rxclkactivehs"};
    if (ppi_vif.cl_ulpsclknot !== 1'b1)          bad = {bad, " cl_ulpsclknot"};
    if (ppi_vif.cl_ulpsactivenot !== 1'b1)       bad = {bad, " cl_ulpsactivenot"};
    if (ppi_vif.init_done !== 1'b1)              bad = {bad, " init_done"};
    if (ppi_vif.stopstate !== act)               bad = {bad, " stopstate"};
    if ((ppi_vif.ulpsactivenot & act) !== act)   bad = {bad, " ulpsactivenot"};
    if ((ppi_vif.rxactivehs & act) !== 4'b0)     bad = {bad, " rxactivehs"};
    if ((ppi_vif.rxvalidhs & act) !== 4'b0)      bad = {bad, " rxvalidhs"};
    if ((ppi_vif.rxsynchs & act) !== 4'b0)       bad = {bad, " rxsynchs"};
    if ((ppi_vif.rxskewcalhs & act) !== 4'b0)    bad = {bad, " rxskewcalhs"};
    if ((ppi_vif.errsoths & act) !== 4'b0)       bad = {bad, " errsoths"};
    if ((ppi_vif.errsotsynchs & act) !== 4'b0)   bad = {bad, " errsotsynchs"};
    if (bad != "")
      `uvm_error("BRINGUP", $sformatf("PPI %s, lanes %b:%s", when, act, bad))
  endfunction

  local task check_irq_low(string when);
    repeat (8) @(posedge clk_vif.sys_clk);
    if (irq_vif.irq !== 1'b0) `uvm_error("BRINGUP", $sformatf("csi2_irq %b %s", irq_vif.irq, when))
  endtask

  local function logic [31:0] stop_bits(logic [3:0] lanes_on);
    logic [31:0] v = '0;
    for (int x = 0; x < 4; x++) v[8 * x] = lanes_on[x];
    return v;
  endfunction

  local task read_reg(uvm_reg rg, output uvm_reg_data_t v);
    uvm_status_e st;
    rg.read(st, v);
    if (st != UVM_IS_OK) `uvm_error("BRINGUP", $sformatf("%s: read failed", rg.get_name()))
  endtask

  local task expect_reg(uvm_reg rg, logic [31:0] exp, string when);
    uvm_reg_data_t v;
    read_reg(rg, v);
    if (v[31:0] !== exp)
      `uvm_error("BRINGUP", $sformatf("%s 0x%08h %s, expected 0x%08h", rg.get_name(), v, when,
                                      exp))
  endtask

endclass
