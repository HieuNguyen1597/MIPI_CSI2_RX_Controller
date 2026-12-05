// File        : deskew_test.svh
// Description : Deskew bursts and lane skew, in PPI mode on +LANES lanes, with the stream path
//               enabled. The D-PHY reports a deskew burst with rxskewcalhs, which a PHY macro
//               for 1500 Mb/s or less does not provide, so the bursts are driven on the PPI.
//               - An initial deskew burst of 4096 byte clocks: LANE_STATUS.laneX_skewcalhs is
//                 set on the lanes in use during the burst and clear after it, and
//                 LANE_ALIGN_STATUS.deskew_burst_seen is set; no lane abort, no SoT error.
//               - Periodic deskew bursts of 128 byte clocks between the lines of a frame: the
//                 frame is received whole.
//               - With 2 lanes or more: frames with the lanes skewed by up to 2 byte clocks, and
//                 a frame with the last lane skewed by SKEW_DEPTH - FIFO_AF_MARGIN - 3 byte
//                 clocks when that is above 2, are received whole; a line outside a frame with a
//                 lane skewed by more than SKEW_DEPTH - FIFO_AF_MARGIN byte clocks is discarded
//                 with abort_fifo_full and lane_align_abort, and the next frame is received
//                 whole.
//               - soft_reset clears deskew_burst_seen.
//               reg_sb compares LANE_ALIGN_STATUS with the model after each burst; ppi_checker
//               checks rxskewcalhs only in the deskew bursts.

class deskew_test extends ctrl_base_test;

  `uvm_component_utils(deskew_test)

  localparam logic [23:0] F_LANE  = 24'h00_0600;  // sot_error, sot_sync_error
  localparam logic [23:0] F_ABORT = 24'h08_0000;  // lane_align_abort

  function new(string name, uvm_component parent);
    super.new(name, parent);
  endfunction

  virtual task test_body();
    logic [31:0] cal = '0;
    for (int x = 0; x < int'(lanes); x++) cal[8 * x + 3] = 1'b1;
    wait (rst_checked);
    bring_up('0, 1'b1);
    wr(env.ral.irq_status, 32'h00FF_FFFF);
    expect_reg(env.ral.lane_align_status, 32'h0, "after bring-up", 32'h40);

    `uvm_info("DESKEW", "initial deskew burst", UVM_LOW)
    fork
      deskew(4096);
      begin
        #(3000.0);
        expect_reg(env.ral.lane_status, cal, "during the deskew burst", 32'h0808_0808);
      end
    join
    #(2000.0);
    expect_reg(env.ral.lane_status, 32'h0, "after the deskew burst", 32'h0808_0808);
    expect_reg(env.ral.lane_align_status, 32'h40, "after the deskew burst", 32'h40);
    flags('0, F_LANE | F_ABORT, "initial deskew burst");
    frame(frame_h);

    `uvm_info("DESKEW", "periodic deskew bursts between the lines", UVM_LOW)
    fnum++;
    send(csi2_short_pkt(2'd0, CSI2_DT_FS, fnum));
    repeat (frame_h) begin
      send(line_pkt(2'd0));
      deskew(128);
    end
    send(csi2_short_pkt(2'd0, CSI2_DT_FE, fnum));
    frame(frame_h);
    flags('0, F_LANE | F_ABORT, "periodic deskew bursts");

    if (lanes > 1) skew();

    soft_reset_pulse();
    expect_reg(env.ral.lane_align_status, 32'h0, "after soft_reset", 32'h40);
    frame(frame_h);
    frame(frame_h);
  endtask

  local task skew();
    int unsigned usable = cfg.dut.skew_depth - cfg.dut.fifo_af_margin;
    int unsigned sk [4];
    logic [3:0]  near = 4'b0001;
    `uvm_info("DESKEW", "lanes skewed by up to 2 byte clocks", UVM_LOW)
    repeat (2) begin
      foreach (sk[x]) sk[x] = $urandom_range(2, 0);
      `uvm_info("DESKEW", $sformatf("skew %p", sk), UVM_LOW)
      fnum++;
      send_skew(csi2_short_pkt(2'd0, CSI2_DT_FS, fnum), sk);
      repeat (frame_h) send_skew(line_pkt(2'd0), sk);
      send_skew(csi2_short_pkt(2'd0, CSI2_DT_FE, fnum), sk);
    end
    frame(frame_h);
    flags('0, F_LANE | F_ABORT, "lanes skewed by up to 2 byte clocks");

    // The largest skew that the PHY Delay FIFO absorbs with a margin for the synchronisation.
    if (usable >= 6) begin
      sk = '{default: 0};
      sk[lanes - 1] = usable - 3;
      `uvm_info("DESKEW", $sformatf("frame with skew %p", sk), UVM_LOW)
      fnum++;
      send_skew(csi2_short_pkt(2'd0, CSI2_DT_FS, fnum), sk);
      repeat (frame_h) send_skew(line_pkt(2'd0), sk);
      send_skew(csi2_short_pkt(2'd0, CSI2_DT_FE, fnum), sk);
      frame(frame_h);
      flags('0, F_LANE | F_ABORT, "last lane skewed within the PHY Delay FIFO");
    end

    // Lane 0 on time, each other lane on time or late by usable + 4 to usable + 12, at least one
    // late.
    sk = '{default: 0};
    for (int x = 1; x < int'(lanes); x++)
      if (x == int'(lanes) - 1 || $urandom_range(1, 0)) sk[x] = usable + $urandom_range(12, 4);
      else near[x] = 1'b1;
    `uvm_info("DESKEW", $sformatf("line outside a frame with skew %p", sk), UVM_LOW)
    send_skew(line_pkt(2'd0), sk);
    flags(F_ABORT, F_LANE, "lane skewed beyond the PHY Delay FIFO");
    expect_reg(env.ral.lane_align_status, (32'(near) << 8) | 32'h50, "after the skewed line",
               32'h0F78);
    frame(frame_h);
    flags('0, F_LANE | F_ABORT, "frame after the skewed line");
  endtask

  local task deskew(int unsigned n);
    csi2_tx_deskew_seq seq = csi2_tx_deskew_seq::type_id::create("deskew_seq");
    seq.n_bytes = n;
    seq.start(env.csi2_tx.sqr);
  endtask

  local task send_skew(csi2_pkt p, int unsigned sk [4]);
    csi2_tx_pkt_seq seq = csi2_tx_pkt_seq::type_id::create("pkt_seq");
    seq.pkt  = p;
    seq.skew = sk;
    seq.start(env.csi2_tx.sqr);
  endtask

endclass
