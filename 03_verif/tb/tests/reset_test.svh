// File        : reset_test.svh
// Description : Resets, in PPI mode on +LANES lanes, with the stream and DMA paths disabled.
//               After the bring-up, lite_aresetn is pulsed during an AXI4-Lite transaction:
//               - after the write address and before the write data, and the other way round: the
//                 register keeps its value;
//               - while a write of 1 to IRQ_STATUS.sot_error is held in ST_BWAIT, errsoths being
//                 held for a whole burst;
//               - while the write response waits for BREADY: the write has been done;
//               - while the read data waits for RREADY, also for a read of GENERIC_SHORT_PACKET
//                 that returns an entry: the next read returns the next entry if the cut read
//                 removed it, and the same entry otherwise.
//               After each pulse IP_VERSION and the register written read back, and the clear
//               strobes, the interrupt flags and the status registers are still compared by
//               irq_checker and reg_sb. Then, with errors recorded before each reset:
//               - soft_reset with the link idle: flags, counters, sticky flags, ERROR_CAPTURE,
//                 FRAME_COUNT, the SoT flags, the abort cause and the short packet FIFO are
//                 cleared; the configuration, active_lanes_applied and the frame_id counter are
//                 kept (the next ERROR_CAPTURE names a later frame_id);
//               - soft_reset during a burst: one lane_align_abort and LANE_ABORT_COUNT 1;
//               - an errsoths pulse inside RST_TAIL after soft_reset: no sot_error flag, while
//                 LANE_STATUS records it;
//               - dphy_rst_req with the clock lane in LP-11: phy_core_rst pulse, Stop State
//                 again, stop_state flag; the datapath keeps its counters;
//               - full_reset: phy_core_rst pulse, every register back to its reset value, the
//                 frame_id counter restarted (the first ERROR_CAPTURE names frame_id 1);
//               - resetn during a burst and with the link idle;
//               - full_reset and dphy_rst_req during a burst.
//               After each of the last six the bring-up is run again or the link restarted, and
//               frames are received.
//               Then with the DMA path enabled and its buffers served:
//               - soft_reset while a buffer is written and the other is owned by software: the
//                 buffer written returns to HW_OWNED with no buf_done_err, the other stays
//                 SW_OWNED_VALID, FRAME_ID keeps both entries, and the buffer is served after
//                 the reset; the next captures are written;
//               - soft_reset with both buffers free, then soft_reset again while buffer 0, the
//                 first claimed after it, is written: every buffer HW_OWNED;
//               - resetn while a buffer is written: every buffer HW_OWNED and FRAME_ID 0, then
//                 the bring-up again;
//               - full_reset while a buffer is written, then the bring-up again; dphy_rst_req
//                 while a buffer is written, the capture then completed and served.

class reset_test extends ctrl_base_test;

  `uvm_component_utils(reset_test)

  function new(string name, uvm_component parent);
    super.new(name, parent);
  endfunction

  virtual task test_body();
    logic [31:0] res, got;
    wait (rst_checked);
    bring_up('0, 1'b0);
    res = env.ral.expected_resolution.get_mirrored_value();
    wr(env.ral.irq_status, 32'h00FF_FFFF);

    `uvm_info("RESET", "lite_aresetn between write address and write data", UVM_LOW)
    cut_write(12'h018, ~res, 0, 40, 0, "AW");
    expect_reg(env.ral.expected_resolution, res, "after a write cut before its data");
    cut_write(12'h018, ~res, 40, 0, 0, "W");
    expect_reg(env.ral.expected_resolution, res, "after a write cut before its address");

    `uvm_info("RESET", "lite_aresetn during ST_BWAIT", UVM_LOW)
    fork
      send(null_pkt(1024 * lanes), '0, '0, 4'b0001);
      begin
        #(1500.0);
        cut_write(12'h044, 32'h200, 0, 0, 0, "BWAIT");
      end
    join
    #(3000.0);
    wr(env.ral.irq_status, 32'h00FF_FFFF);
    expect_reg(env.ral.irq_status, 32'h0, "after the cut clear");

    `uvm_info("RESET", "lite_aresetn with BVALID waiting for BREADY", UVM_LOW)
    cut_write(12'h018, ~res, 0, 0, 40, "BVALID");
    void'(env.ral.expected_resolution.predict(~res));
    expect_reg(env.ral.expected_resolution, ~res, "after a write cut in its response");
    wr(env.ral.expected_resolution, res);

    `uvm_info("RESET", "lite_aresetn with RVALID waiting for RREADY", UVM_LOW)
    cut_read(12'h018, "RVALID", got);
    if (got !== res) fail($sformatf("cut read 0x%08h, expected 0x%08h", got, res));
    expect_reg(env.ral.expected_resolution, res, "after a read cut in its response");
    gsp_cut();

    soft_reset_idle();
    soft_reset_burst();
    rst_tail();
    dphy_reset();
    full_reset();
    resetn_burst();
    resetn_idle();
    full_reset_burst();
    dphy_reset_burst();
    dma_soft_reset();
    dma_soft_reset0();
    dma_resetn();
    dma_full_reset();
    dma_dphy_reset();
  endtask

  // ------------------------------------------------------------------------------------------
  // Datapath resets
  // ------------------------------------------------------------------------------------------

  // Errors for every counter, a frame with a CRC error, a SoT error, a lane abort and a short
  // packet in the FIFO.
  local task make_errors();
    csi2_pkt p = csi2_short_pkt(2'd0, 6'h08, 16'h1234);
    p.hdr_flip = 32'h0000_0010;
    send(p);
    frame(frame_h);
    frame(frame_h, 1);
    frame(frame_h);
    send(csi2_short_pkt(2'd1, 6'h0C, 16'h5678), 4'b0001);
    send(csi2_short_pkt(2'd0, 6'h08, 16'h0000), '0, 4'b0001);
    #(3000.0);
  endtask

  // ls: LANE_STATUS, the Stop State bits of the lanes enabled.
  local task expect_cleared(string when, logic [31:0] ls);
    expect_reg(env.ral.irq_status, 32'h0, when);
    expect_reg(env.ral.ecc_error_count, 32'h0, when);
    expect_reg(env.ral.crc_error_count, 32'h0, when);
    expect_reg(env.ral.frame_drop_count, 32'h0, when);
    expect_reg(env.ral.lane_abort_count, 32'h0, when);
    expect_reg(env.ral.packet_count, 32'h0, when);
    expect_reg(env.ral.frame_count, 32'h0, when);
    expect_reg(env.ral.error_capture, 32'h0, when);
    expect_reg(env.ral.buffer_status, 32'h0, when, 32'h000F_0000);
    expect_reg(env.ral.core_status, 32'h0, when, 32'h0000_109C);
    expect_reg(env.ral.lane_align_status, 32'h0, when, 32'h0000_0F78);
    expect_reg(env.ral.lane_status, ls, when);
    expect_reg(env.ral.generic_short_packet, 32'h0, when);
  endtask

  // fault_frame_id of ERROR_CAPTURE after a CRC error in a line of the next capture.
  local task fault_fid(output logic [13:0] fid);
    uvm_reg_data_t v;
    frame(frame_h, 1);
    #(3000.0);
    rd(env.ral.error_capture, v);
    fid = v[29:16];
  endtask

  local task soft_reset_idle();
    logic [13:0]   f0, f1;
    uvm_reg_data_t pc;
    `uvm_info("RESET", "soft_reset with the link idle", UVM_LOW)
    make_errors();
    fault_fid(f0);
    rd(env.ral.protocol_config, pc);
    soft_reset_pulse();
    expect_cleared("after soft_reset", stop_bits(vseq.lane_mask()));
    expect_reg(env.ral.protocol_config, pc[31:0], "after soft_reset");
    expect_reg(env.ral.expected_resolution, {16'(frame_h), 16'(frame_w)}, "after soft_reset");
    frame(frame_h);
    fault_fid(f1);
    if (f1 <= f0) fail($sformatf("fault_frame_id %0d after soft_reset, %0d before", f1, f0));
    wr(env.ral.irq_status, 32'h00FF_FFFF);
  endtask

  // MAS 9.2: the burst is ended with one lane abort, normally after RST_TAIL.
  local task soft_reset_burst();
    `uvm_info("RESET", "soft_reset during a burst", UVM_LOW)
    fork
      send(null_pkt(1024 * lanes));
      begin
        #(1500.0);
        soft_reset_pulse();
      end
    join
    #(3000.0);
    expect_reg(env.ral.irq_status, 32'h08_0000, "after soft_reset during a burst");
    expect_reg(env.ral.lane_abort_count, 32'h1, "after soft_reset during a burst");
    wr(env.ral.irq_status, 32'h00FF_FFFF);
    soft_reset_pulse();
  endtask

  // The burst starts right after the release, so that errsoths reaches the core about 0.6 us
  // later, inside RST_TAIL.
  local task rst_tail();
    realtime tail = cfg.dut.rst_tail * 1000.0 / cfg.clk.sys_mhz;
    `uvm_info("RESET", $sformatf("errsoths inside RST_TAIL (%0.0f ns)", tail), UVM_LOW)
    soft_reset(1'b1);
    #(500.0);
    soft_reset(1'b0);
    #(200.0);
    send(csi2_short_pkt(2'd0, 6'h08, 16'h00AA), 4'b0001);
    #(3000.0);
    expect_reg(env.ral.irq_status, 32'h0, "after errsoths inside RST_TAIL");
    expect_reg(env.ral.lane_status, stop_bits(vseq.lane_mask()) | 32'h2,
               "after errsoths inside RST_TAIL");
    drain_gsp();
    soft_reset_pulse();
  endtask

  // ------------------------------------------------------------------------------------------
  // PHY reset, full_reset, resetn
  // ------------------------------------------------------------------------------------------

  local task dphy_reset();
    uvm_reg_data_t c0;
    `uvm_info("RESET", "dphy_rst_req during operation", UVM_LOW)
    make_errors();
    rd(env.ral.ecc_error_count, c0);
    clock(1'b0);
    wr(env.ral.irq_status, 32'h00FF_FFFF);
    fork
      check_phy_rst_pulse("dphy_rst_req");
      wr(env.ral.phy_config, env.ral.phy_config.get_mirrored_value() |
         (uvm_reg_data_t'(1) << env.ral.phy_config.dphy_rst_req.get_lsb_pos()));
    join
    wait_stop("after dphy_rst_req");
    #(1000.0);
    expect_reg(env.ral.irq_status, 32'h0000_0800, "after dphy_rst_req");
    expect_reg(env.ral.ecc_error_count, c0[31:0], "after dphy_rst_req");
    clock(1'b1);
    frames_after("dphy_rst_req");
  endtask

  local task full_reset();
    logic [13:0] fid;
    `uvm_info("RESET", "full_reset", UVM_LOW)
    make_errors();
    clock(1'b0);
    fork
      check_phy_rst_pulse("full_reset");
      wr(env.ral.core_config, 32'h4);
    join
    wait_reset_done("after full_reset");
    expect_cleared("after full_reset", 32'h0);
    expect_reg(env.ral.expected_resolution, 32'h0, "after full_reset");
    bring_up('0, 1'b0);
    fault_fid(fid);
    if (fid != 14'd1)
      fail($sformatf("fault_frame_id %0d of the first capture after full_reset", fid));
    frames_after("full_reset");
  endtask

  local task resetn_burst();
    clk_rst_op_seq seq = clk_rst_op_seq::type_id::create("core_rst");
    `uvm_info("RESET", "resetn during a burst", UVM_LOW)
    make_errors();
    fork
      send(null_pkt(1024 * lanes));
      begin
        #(1500.0);
        seq.target = CLK_RST_CORE;
        seq.op     = CLK_RST_ASSERT;
        seq.start(env.clk_rst.sqr);
        #(10_000.0);
        seq.op = CLK_RST_RELEASE;
        seq.start(env.clk_rst.sqr);
      end
    join
    clock(1'b0);
    wait_reset_done("after resetn");
    expect_cleared("after resetn", 32'h0);
    bring_up('0, 1'b0);
    frames_after("resetn");
  endtask

  local task resetn_idle();
    clk_rst_op_seq seq = clk_rst_op_seq::type_id::create("core_rst");
    `uvm_info("RESET", "resetn with the link idle", UVM_LOW)
    clock(1'b0);
    seq.target = CLK_RST_CORE;
    seq.op     = CLK_RST_ASSERT;
    seq.start(env.clk_rst.sqr);
    #(10_000.0);
    seq.op = CLK_RST_RELEASE;
    seq.start(env.clk_rst.sqr);
    wait_reset_done("after resetn with the link idle");
    expect_cleared("after resetn with the link idle", 32'h0);
    bring_up('0, 1'b0);
    frames_after("resetn with the link idle");
  endtask

  // The PPI driver does not cut a burst at phy_core_rst as the PHY does: the burst is short
  // enough to end while the core is held in reset, which starts 100 ns after rxactivehs rises.
  local task full_reset_burst();
    `uvm_info("RESET", "full_reset during a burst", UVM_LOW)
    fork
      send(null_pkt(64 * lanes));
      begin
        wait (ppi_vif.rxactivehs[0] === 1'b1);
        #(100.0);
        wr(env.ral.core_config, 32'h4);
      end
    join
    clock(1'b0);
    wait_reset_done("after full_reset during a burst");
    expect_cleared("after full_reset during a burst", 32'h0);
    bring_up('0, 1'b0);
    frames_after("full_reset during a burst");
  endtask

  // PHY reset only: the datapath keeps running, and frames follow once Stop State is back.
  local task dphy_reset_burst();
    `uvm_info("RESET", "dphy_rst_req during a burst", UVM_LOW)
    fork
      send(null_pkt(1024 * lanes));
      begin
        #(1500.0);
        wr(env.ral.phy_config, env.ral.phy_config.get_mirrored_value() |
           (uvm_reg_data_t'(1) << env.ral.phy_config.dphy_rst_req.get_lsb_pos()));
      end
    join
    clock(1'b0);
    wait_stop("after dphy_rst_req during a burst");
    clock(1'b1);
    wr(env.ral.irq_status, 32'h00FF_FFFF);
    frames_after("dphy_rst_req during a burst");
  endtask

  // ------------------------------------------------------------------------------------------
  // Resets during DMA writes
  // ------------------------------------------------------------------------------------------

  // DMA path configured and started, with the buffer service in the background.
  local task dma_setup(output csi2rx_dma_vseq svc);
    wr(env.ral.dma_buffer0_addr, 32'h1000_0000);
    wr(env.ral.dma_buffer1_addr, 32'h1010_0000);
    wr(env.ral.dma_buffer_size, 32'h0001_0000);
    wr(env.ral.meta_area_size, 32'h0000_0200);
    env.ral.line_pitch.bytes_per_line.set(frame_w * 5 / 4);
    env.ral.line_pitch.line_padding.set(0);
    wr(env.ral.line_pitch, env.ral.line_pitch.get());
    env.ral.dma_control.err_frame_policy.set(1);
    env.ral.dma_control.dma_format.set(0);
    env.ral.dma_control.dma_abort.set(0);
    env.ral.dma_control.dma_enable.set(1);
    env.ral.dma_control.dma_start.set(1);
    wr(env.ral.dma_control, env.ral.dma_control.get());
    svc     = csi2rx_dma_vseq::type_id::create("dma_service");
    svc.env = env;
    fork
      svc.start(null);
    join_none
  endtask

  // Frame Start and the first two lines of a frame.
  local task frame_head();
    send(csi2_short_pkt(2'd0, CSI2_DT_FS, ++fnum));
    repeat (2) send(line_pkt(2'd0));
  endtask

  local task wait_served(csi2rx_dma_vseq svc);
    realtime t0 = $realtime;
    while ((env.dma.st[0] inside {DMA_ST_SW_VALID, DMA_ST_SW_ERROR} ||
            env.dma.st[1] inside {DMA_ST_SW_VALID, DMA_ST_SW_ERROR}) && $realtime - t0 < 100_000.0)
      #(1000.0);
    #(3000.0);
  endtask

  local task dma_stop(csi2rx_dma_vseq svc);
    bit aborted;
    svc.dma_stop(aborted);
    svc.stop();
    wait (!svc.is_running());
  endtask

  local task dma_soft_reset();
    csi2rx_dma_vseq svc;
    uvm_reg_data_t  v, fid;
    `uvm_info("RESET", "soft_reset during DMA writes", UVM_LOW)
    dma_setup(svc);
    svc.hold = '{1'b1, 1'b1};
    frame(frame_h);
    frame_head();
    #(5000.0);
    rd(env.ral.buffer_ownership, v);
    if (v[3:0] !== 4'b0001) fail($sformatf("BUFFER_OWNERSHIP 0x%01h before soft_reset", v[3:0]));
    rd(env.ral.frame_id, fid);
    if (env.dma.cap[0] == null || fid[13:0] !== uvm_reg_data_t'(env.dma.cap[0].fid))
      fail($sformatf("FRAME_ID 0x%08h before soft_reset, buffer 0 holds no such capture", fid));
    soft_reset_pulse();
    // FRAME_ID is cleared by resetn only: both entries are kept.
    expect_reg(env.ral.frame_id, fid, "after soft_reset");
    repeat (frame_h - 2) send(line_pkt(2'd0));
    send(csi2_short_pkt(2'd0, CSI2_DT_FE, fnum));
    #(env.dma.drain_ns);
    expect_reg(env.ral.buffer_ownership, 32'h1, "after soft_reset");
    rd(env.ral.irq_status, v);
    if (v[17] !== 1'b0) fail("buf_done_err after soft_reset");
    svc.hold = '{1'b0, 1'b0};
    wait_served(svc);
    repeat (3) begin
      frame(frame_h);
      wait_served(svc);
    end
    env.ral.dma_control.dma_start.set(0);
    wr(env.ral.dma_control, env.ral.dma_control.get());
    frame(frame_h);
    wait_served(svc);
    dma_stop(svc);
    wr(env.ral.irq_status, 32'h00FF_FFFF);
  endtask

  // After a soft_reset with both buffers free, buffer 0 is claimed first: it is the one written
  // at the second soft_reset, and returns to HW_OWNED.
  local task dma_soft_reset0();
    csi2rx_dma_vseq svc;
    `uvm_info("RESET", "soft_reset while buffer 0 is written", UVM_LOW)
    soft_reset_pulse();
    dma_setup(svc);
    frame_head();
    #(3000.0);
    if (env.dma.st[0] != DMA_ST_WRITE) fail("buffer 0 not written after soft_reset");
    soft_reset_pulse();
    repeat (frame_h - 2) send(line_pkt(2'd0));
    send(csi2_short_pkt(2'd0, CSI2_DT_FE, fnum));
    #(env.dma.drain_ns);
    expect_reg(env.ral.buffer_ownership, 32'h0, "after soft_reset while buffer 0 is written");
    frame(frame_h);
    wait_served(svc);
    env.ral.dma_control.dma_start.set(0);
    wr(env.ral.dma_control, env.ral.dma_control.get());
    frame(frame_h);
    wait_served(svc);
    dma_stop(svc);
    wr(env.ral.irq_status, 32'h00FF_FFFF);
  endtask

  local task dma_resetn();
    csi2rx_dma_vseq svc;
    clk_rst_op_seq  seq = clk_rst_op_seq::type_id::create("core_rst");
    `uvm_info("RESET", "resetn during DMA writes", UVM_LOW)
    dma_setup(svc);
    frame(frame_h);
    wait_served(svc);
    frame(frame_h);
    svc.stop();
    wait (!svc.is_running());
    // The reset comes once the first lines are written, with the frame still open, so that the
    // DMA model holds every line the buffer received.
    frame_head();
    #(3000.0);
    if (env.dma.st[0] != DMA_ST_WRITE && env.dma.st[1] != DMA_ST_WRITE)
      fail("no buffer written before resetn");
    seq.target = CLK_RST_CORE;
    seq.op     = CLK_RST_ASSERT;
    seq.start(env.clk_rst.sqr);
    #(10_000.0);
    seq.op = CLK_RST_RELEASE;
    seq.start(env.clk_rst.sqr);
    clock(1'b0);
    wait_reset_done("after resetn");
    expect_reg(env.ral.buffer_ownership, 32'h0, "after resetn");
    expect_reg(env.ral.frame_id, 32'h0, "after resetn");
    bring_up('0, 1'b0);
    frames_after("resetn during DMA writes");
  endtask

  local task dma_full_reset();
    csi2rx_dma_vseq svc;
    `uvm_info("RESET", "full_reset during DMA writes", UVM_LOW)
    dma_setup(svc);
    frame(frame_h);
    wait_served(svc);
    svc.stop();
    wait (!svc.is_running());
    frame_head();
    #(3000.0);
    if (env.dma.st[0] != DMA_ST_WRITE && env.dma.st[1] != DMA_ST_WRITE)
      fail("no buffer written before full_reset");
    wr(env.ral.core_config, 32'h4);
    clock(1'b0);
    wait_reset_done("after full_reset during DMA writes");
    expect_reg(env.ral.buffer_ownership, 32'h0, "after full_reset during DMA writes");
    bring_up('0, 1'b0);
    frames_after("full_reset during DMA writes");
  endtask

  local task dma_dphy_reset();
    csi2rx_dma_vseq svc;
    `uvm_info("RESET", "dphy_rst_req during DMA writes", UVM_LOW)
    dma_setup(svc);
    frame(frame_h);
    wait_served(svc);
    frame_head();
    #(3000.0);
    if (env.dma.st[0] != DMA_ST_WRITE && env.dma.st[1] != DMA_ST_WRITE)
      fail("no buffer written before dphy_rst_req");
    wr(env.ral.phy_config, env.ral.phy_config.get_mirrored_value() |
       (uvm_reg_data_t'(1) << env.ral.phy_config.dphy_rst_req.get_lsb_pos()));
    clock(1'b0);
    wait_stop("after dphy_rst_req during DMA writes");
    clock(1'b1);
    repeat (frame_h - 2) send(line_pkt(2'd0));
    send(csi2_short_pkt(2'd0, CSI2_DT_FE, fnum));
    wait_served(svc);
    frame(frame_h);
    wait_served(svc);
    dma_stop(svc);
    wr(env.ral.irq_status, 32'h00FF_FFFF);
  endtask

  // Stop State on the clock lane and on the lanes in use.
  local task wait_stop(string when);
    uvm_reg_data_t v, ps;
    realtime       t0 = $realtime;
    do begin
      #(1000.0);
      rd(env.ral.lane_status, v);
      rd(env.ral.phy_status, ps);
    end while (((v[31:0] & 32'h0101_0101) !== stop_bits(vseq.lane_mask()) ||
                fld(env.ral.phy_status.cl_stopstate, ps) !== 1) && $realtime - t0 < 100_000.0);
    if ((v[31:0] & 32'h0101_0101) !== stop_bits(vseq.lane_mask()) ||
        fld(env.ral.phy_status.cl_stopstate, ps) !== 1)
      fail($sformatf("no Stop State %s: LANE_STATUS 0x%08h PHY_STATUS 0x%08h", when, v, ps));
  endtask

  local task wait_reset_done(string when);
    uvm_reg_data_t v;
    realtime       t0 = $realtime;
    do begin
      #(1000.0);
      rd(env.ral.core_status, v);
    end while (v[0] !== 1'b0 && $realtime - t0 < 100_000.0);
    if (v[0] !== 1'b0) fail({"reset_in_progress still 1 ", when});
  endtask

  local function uvm_reg_data_t fld(uvm_reg_field f, uvm_reg_data_t v);
    return (v >> f.get_lsb_pos()) & ((uvm_reg_data_t'(1) << f.get_n_bits()) - 1);
  endfunction

  // The first frame ends a capture still open before the reset, which may have been dropped.
  local task frames_after(string what);
    uvm_reg_data_t v;
    frame(frame_h);
    #(3000.0);
    wr(env.ral.irq_status, 32'h00FF_FFFF);
    frame(frame_h);
    frame(frame_h);
    #(3000.0);
    rd(env.ral.irq_status, v);
    if (v[15] !== 1'b1 || v[14] !== 1'b0)
      fail($sformatf("frames after %s: IRQ_STATUS 0x%06h", what, v[23:0]));
    wr(env.ral.irq_status, 32'h00FF_FFFF);
  endtask

  // A write of v to addr with the given delays; lite_aresetn falls on the stage named by at.
  local task cut_write(logic [11:0] addr, logic [31:0] v, int unsigned aw_delay,
                       int unsigned w_delay, int unsigned b_delay, string at);
    axil_access_seq seq = axil_access_seq::type_id::create("cut_write");
    seq.kind     = AXIL_WRITE;
    seq.addr     = addr;
    seq.data     = v;
    seq.aw_delay = aw_delay;
    seq.w_delay  = w_delay;
    seq.b_delay  = b_delay;
    fork
      seq.start(env.axil.sqr);
      begin
        case (at)
          "AW":     wait (axil_vif.awvalid === 1'b1 && axil_vif.awready === 1'b1);
          "W":      wait (axil_vif.wvalid === 1'b1);
          "BVALID": wait (axil_vif.bvalid === 1'b1);
          default:  wait (axil_vif.wvalid === 1'b1);
        endcase
        repeat (4) @(posedge clk_vif.lite_aclk);
        lite_pulse(at);
      end
    join
    check_bus(at);
  endtask

  local task cut_read(logic [11:0] addr, string at, output logic [31:0] data);
    axil_access_seq seq = axil_access_seq::type_id::create("cut_read");
    seq.kind    = AXIL_READ;
    seq.addr    = addr;
    seq.r_delay = 40;
    fork
      seq.start(env.axil.sqr);
      begin
        wait (axil_vif.rvalid === 1'b1);
        data = axil_vif.rdata;
        repeat (4) @(posedge clk_vif.lite_aclk);
        lite_pulse(at);
      end
    join
    check_bus(at);
  endtask

  // Two entries in the FIFO; the read of the first is cut in its response.
  local task gsp_cut();
    logic [23:0]   e [2];
    logic [31:0]   got;
    int unsigned   pops;
    bit            popped;
    uvm_reg_data_t v;
    `uvm_info("RESET", "lite_aresetn in a read of GENERIC_SHORT_PACKET", UVM_LOW)
    drain_gsp();
    for (int k = 0; k < 2; k++) begin
      logic [15:0] d = 16'($urandom());
      send(csi2_short_pkt(2'd0, 6'h08, d));
      e[k] = {d, 2'd0, 6'h08};
    end
    #(2000.0);
    pops = env.irq_chk.n_pops;
    cut_read(12'h070, "GSP RVALID", got);
    if (got !== {8'd0, e[0]})
      fail($sformatf("cut read of the FIFO head 0x%08h, expected 0x%08h", got, e[0]));
    #(1000.0);
    popped = (env.irq_chk.n_pops != pops);
    if (popped) env.ctrl_model.gsp_pop();
    `uvm_info("RESET", $sformatf("the cut read %s the head entry",
                                 popped ? "removed" : "did not remove"), UVM_LOW)
    rd(env.ral.generic_short_packet, v);
    if (v[31:0] !== {8'd0, popped ? e[1] : e[0]})
      fail($sformatf("GENERIC_SHORT_PACKET 0x%08h after the cut read, expected 0x%08h", v,
                     popped ? e[1] : e[0]));
    drain_gsp();
  endtask

  local task lite_pulse(string at);
    clk_rst_op_seq seq = clk_rst_op_seq::type_id::create("lite_rst");
    `uvm_info("RESET", {"lite_aresetn low at ", at}, UVM_MEDIUM)
    seq.target = CLK_RST_LITE;
    seq.op     = CLK_RST_ASSERT;
    seq.start(env.clk_rst.sqr);
    repeat (4) @(posedge clk_vif.lite_aclk);
    seq.op = CLK_RST_RELEASE;
    seq.start(env.clk_rst.sqr);
    repeat (4) @(posedge clk_vif.lite_aclk);
  endtask

  local task check_bus(string at);
    expect_reg(env.ral.ip_version, 32'h0001_0200, {"after lite_aresetn at ", at});
  endtask

endclass
