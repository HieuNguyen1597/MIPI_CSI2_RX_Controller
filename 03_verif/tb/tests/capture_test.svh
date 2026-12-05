// File        : capture_test.svh
// Description : Capture tracking and frame context, in PHY or PPI mode on +LANES lanes, with the
//               stream and DMA paths disabled.
//               Timestamps: TIMESTAMP_LO and TIMESTAMP_HI hold the timestamp of the last
//               published capture, taken at its lead Frame Start; in linear mode a capture is
//               published at the next lead Frame Start. After the bring-up the timestamp counter
//               of the core is loaded with 2^32 - 2 us, and frames A, B, C are sent, A starting
//               before the carry into the upper half and B after it:
//               - after B: the timestamp of A, upper half 0, at or above the loaded value;
//               - after C: the timestamp of B, upper half 1, above that of A;
//               - TIMESTAMP_HI read again without a TIMESTAMP_LO read returns the same value;
//               - soft_reset clears the published timestamp but not the counter: after two more
//                 frames the timestamp is above that of B.
//               Frame context, each capture checked with frame_received and FRAME_COUNT:
//               - VCn_IMAGE_INFO1/2 after RAW10 and RAW12 frames; resolution_mismatch with
//                 width_mismatch for a short line and height_mismatch for a missing line and for
//                 a frame of one line;
//               - staggered HDR with VC0 as lead channel: one capture per pair, both channels
//                 published;
//               - two captures open at once, and a third lead Frame Start that finds no free slot
//                 and is an orphan;
//               - vc_exposure_map = 1: HDR captures led by VC1, VC0 alone is an orphan and
//                 nothing is published, VC1 alone gives linear captures;
//               - FRAME_ID reads 0, no buffer being claimed with the DMA path disabled.
//               reg_sb compares each TIMESTAMP_LO and FRAME_COUNT read with the core and each
//               TIMESTAMP_HI read with the upper half at the last TIMESTAMP_LO read.

class capture_test extends ctrl_base_test;

  `uvm_component_utils(capture_test)

  localparam logic [63:0] TS_START = 64'h0000_0000_FFFF_F830;   // 2^32 - 2000 ns
  localparam logic [23:0] F_RECV   = 24'h00_8000;
  localparam logic [23:0] F_RES    = 24'h10_0000;
  localparam logic [23:0] F_ERR    = 24'h00_400F;   // frame_dropped, frame sync and level errors

  function new(string name, uvm_component parent);
    super.new(name, parent);
    ppi_only = 1'b0;
  endfunction

  virtual task test_body();
    wait (rst_checked);
    bring_up('0, 1'b0);
    expect_ts(64'd0, "before the first capture");
    timestamps();
    context_regs();
    hdr_captures();
    lead_vc1();
    expect_reg(env.ral.frame_id, 32'h0, "with the DMA path disabled");
  endtask

  // ------------------------------------------------------------------------------------------
  // Timestamps
  // ------------------------------------------------------------------------------------------

  local task timestamps();
    logic [63:0]   ts_a, ts_b, ts;
    uvm_reg_data_t hi;
    `uvm_info("CAPTURE", "captures across 2^32 ns", UVM_LOW)
    tap_vif.preset(CSI2RX_PRESET_TS_NS, TS_START);
    frame(frame_h);
    frame(frame_h);
    read_ts(ts_a);
    if (ts_a[63:32] !== 32'd0 || ts_a < TS_START)
      fail($sformatf("timestamp of the first capture 0x%016h, loaded 0x%016h", ts_a, TS_START));
    frame(frame_h);
    read_ts(ts_b);
    if (ts_b[63:32] !== 32'd1 || ts_b <= ts_a)
      fail($sformatf("timestamp of the second capture 0x%016h, first 0x%016h", ts_b, ts_a));
    rd(env.ral.timestamp_hi, hi);
    if (hi[31:0] !== ts_b[63:32])
      fail($sformatf("TIMESTAMP_HI read again 0x%08h, expected 0x%08h", hi, ts_b[63:32]));

    `uvm_info("CAPTURE", "timestamp across soft_reset", UVM_LOW)
    soft_reset_pulse();
    expect_ts(64'd0, "after soft_reset");
    frame(frame_h);
    frame(frame_h);
    read_ts(ts);
    if (ts <= ts_b) fail($sformatf("timestamp 0x%016h after soft_reset, 0x%016h before", ts, ts_b));
  endtask

  local task read_ts(output logic [63:0] ts);
    uvm_reg_data_t lo, hi;
    rd(env.ral.timestamp_lo, lo);
    rd(env.ral.timestamp_hi, hi);
    ts = {hi[31:0], lo[31:0]};
  endtask

  local task expect_ts(logic [63:0] exp, string when);
    logic [63:0] ts;
    read_ts(ts);
    if (ts !== exp) fail($sformatf("timestamp 0x%016h %s, expected 0x%016h", ts, when, exp));
  endtask

  // ------------------------------------------------------------------------------------------
  // Frame context
  // ------------------------------------------------------------------------------------------

  // In linear mode a capture ends at the next lead Frame Start, while IMAGE_INFO is published
  // at Frame End.
  local task context_regs();
    csi2_pkt     q [$];
    int unsigned wc10 = frame_w * 5 / 4;
    `uvm_info("CAPTURE", "IMAGE_INFO of RAW10 and RAW12 frames", UVM_LOW)
    wr(env.ral.irq_status, 32'h00FF_FFFF);
    frame_pkts(q, 2'd0);
    send_all(q);
    flags(F_RECV, F_RES | F_ERR, "RAW10 frame");
    info(1'b0, frame_h, wc10, CSI2_DT_RAW10, 2'b00, "after a RAW10 frame");
    frame_pkts(q, 2'd0, frame_h, CSI2_DT_RAW12);
    send_all(q);
    flags(F_RECV, F_RES | F_ERR, "RAW12 frame");
    info(1'b0, frame_h, frame_w * 3 / 2, CSI2_DT_RAW12, 2'b00, "after a RAW12 frame");

    `uvm_info("CAPTURE", "resolution mismatch", UVM_LOW)
    frame_pkts(q, 2'd0);
    q[2] = line_pkt(2'd0, CSI2_DT_RAW10, frame_w - 4);
    send_all(q);
    flags(F_RES | F_RECV, F_ERR, "line 4 pixels short");
    info(1'b0, frame_h, wc10, CSI2_DT_RAW10, 2'b01, "after a line 4 pixels short");
    frame_pkts(q, 2'd0, frame_h - 1);
    send_all(q);
    flags(F_RES | F_RECV, F_ERR, "frame one line short");
    info(1'b0, frame_h - 1, wc10, CSI2_DT_RAW10, 2'b10, "after a frame one line short");
    frame_pkts(q, 2'd0, 1);
    send_all(q);
    flags(F_RES | F_RECV, F_ERR, "frame of one line");
    info(1'b0, 1, wc10, CSI2_DT_RAW10, 2'b10, "after a frame of one line");
  endtask

  local task info(bit vc, int unsigned lines, int unsigned bytes, logic [5:0] dt,
                  logic [1:0] mm, string when);
    expect_reg(vc ? env.ral.vc1_image_info1 : env.ral.vc0_image_info1,
               {16'(lines), 16'(bytes)}, when);
    expect_reg(vc ? env.ral.vc1_image_info2 : env.ral.vc0_image_info2, {24'd0, mm, dt}, when);
  endtask

  // ------------------------------------------------------------------------------------------
  // Staggered HDR
  // ------------------------------------------------------------------------------------------

  // An HDR capture ends when both of its frames have ended.
  local task hdr_captures();
    csi2_pkt       q [$], a [$], b [$], c [$], lag [$];
    uvm_reg_data_t c0;
    `uvm_info("CAPTURE", "staggered HDR led by VC0", UVM_LOW)
    frame(frame_h);
    rd(env.ral.frame_count, c0);
    for (int k = 0; k < 2; k++) begin
      hdr_pkts(q, 1'b0, frame_h, k);
      send_all(q);
    end
    flags(F_RECV, F_RES | F_ERR, "HDR captures");
    // the linear capture before them and the two HDR captures
    expect_reg(env.ral.frame_count, 32'(c0 + 3), "after HDR captures");
    info(1'b0, frame_h, frame_w * 5 / 4, CSI2_DT_RAW10, 2'b00, "after HDR captures");
    info(1'b1, frame_h, frame_w * 5 / 4, CSI2_DT_RAW10, 2'b00, "after HDR captures");

    `uvm_info("CAPTURE", "two captures open, a third lead Frame Start an orphan", UVM_LOW)
    rd(env.ral.frame_count, c0);
    frame_pkts(a, 2'd0);
    frame_pkts(lag, 2'd1);
    frame_pkts(b, 2'd0);
    frame_pkts(c, 2'd0);
    // A: lead frame with its lag frame started; B: lead frame waiting for its lag frame.
    send(a.pop_front());
    send(lag.pop_front());
    send_all(a);
    send_all(b);
    // C finds both slots open; B then ends with its lead frame only, A with its lag frame.
    send_all(c);
    send_all(lag);
    flags(F_RECV, F_RES | F_ERR, "captures A and B");
    expect_reg(env.ral.frame_count, 32'(c0 + 2), "after captures A and B, C an orphan");
  endtask

  // ------------------------------------------------------------------------------------------
  // vc_exposure_map = 1
  // ------------------------------------------------------------------------------------------

  local task lead_vc1();
    csi2_pkt       q [$];
    uvm_reg_data_t c0;
    `uvm_info("CAPTURE", "vc_exposure_map = 1", UVM_LOW)
    vc_map = 1'b1;
    env.ral.protocol_config.vc_exposure_map.set(1);
    wr(env.ral.protocol_config, env.ral.protocol_config.get());
    #(1000.0);
    wr(env.ral.irq_status, 32'h00FF_FFFF);
    rd(env.ral.frame_count, c0);
    for (int k = 0; k < 2; k++) begin
      hdr_pkts(q, 1'b1);
      send_all(q);
    end
    flags(F_RECV, F_RES | F_ERR, "HDR captures led by VC1");
    expect_reg(env.ral.frame_count, 32'(c0 + 2), "after HDR captures led by VC1");

    `uvm_info("CAPTURE", "VC0 alone with VC1 as lead channel", UVM_LOW)
    for (int k = 0; k < 3; k++) begin
      frame_pkts(q, 2'd0);
      send_all(q);
    end
    flags('0, F_RECV | F_RES | F_ERR, "VC0 frames with VC1 as lead channel");
    expect_reg(env.ral.frame_count, 32'(c0 + 2), "after VC0 frames with VC1 as lead channel");

    `uvm_info("CAPTURE", "VC1 alone as lead channel", UVM_LOW)
    frame_pkts(q, 2'd1, frame_h, CSI2_DT_RAW12);
    send_all(q);
    frame_pkts(q, 2'd1);
    send_all(q);
    flags(F_RECV, F_RES | F_ERR, "VC1 frames as lead channel");
    expect_reg(env.ral.frame_count, 32'(c0 + 3), "after two VC1 frames as lead channel");
    info(1'b1, frame_h, frame_w * 5 / 4, CSI2_DT_RAW10, 2'b00, "after VC1 frames");
  endtask

endclass
