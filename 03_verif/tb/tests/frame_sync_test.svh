// File        : frame_sync_test.svh
// Description : Frame synchronisation errors and lost frame boundaries, in PHY or PPI mode on
//               +LANES lanes, with the stream and DMA paths disabled; VC0 is the lead channel.
//               After the bring-up:
//               - Frame Start with the frame open: frame_sync_err_vc0, the open frame closed with
//                 no resolution check and no frame_level_err;
//               - Frame End with no frame open on VC0 and VC1, image line outside a frame on VC1;
//               - lost Frame End: the next Frame Start closes the frame, which is still received;
//               - staggered HDR captures: a whole one, one with the lead Frame Start lost (the lag
//                 frame is an orphan and nothing is received), one with the lag Frame Start lost
//                 (the capture ends at the next lead Frame Start with its lead frame only), one
//                 with the lag Frame End lost (the next lag Frame Start finds the frame open:
//                 frame_sync_err_vc1);
//               - a frame that never closes, ended by core_enable = 0 (capture dropped) and by
//                 soft_reset (no capture ends, FRAME_COUNT cleared); frames are received again
//                 after each.
//               The control model predicts the captures, so irq_checker also checks frame_received,
//               frame_dropped and FRAME_COUNT.

class frame_sync_test extends ctrl_base_test;

  `uvm_component_utils(frame_sync_test)

  localparam logic [23:0] F_LEVEL = 24'h00_0005;
  localparam logic [23:0] F_SYNC0 = 24'h00_0002;
  localparam logic [23:0] F_SYNC1 = 24'h00_0008;
  localparam logic [23:0] F_DROP  = 24'h00_4000;
  localparam logic [23:0] F_RECV  = 24'h00_8000;
  localparam logic [23:0] F_RES   = 24'h10_0000;

  function new(string name, uvm_component parent);
    super.new(name, parent);
    ppi_only = 1'b0;
  endfunction

  virtual task test_body();
    csi2_pkt q [$];
    wait (rst_checked);
    bring_up('0, 1'b0);
    wr(env.ral.irq_status, 32'h00FF_FFFF);

    `uvm_info("FSYNC", "Frame Start with the frame open", UVM_LOW)
    frame_pkts(q, 2'd0);
    q = q[0:2];
    send_all(q);
    frame(frame_h);
    frame(frame_h);
    flags(F_SYNC0 | F_RECV, F_RES | F_LEVEL | F_DROP, "Frame Start with the frame open");

    `uvm_info("FSYNC", "Frame End and image line with no frame open", UVM_LOW)
    send(csi2_short_pkt(2'd0, CSI2_DT_FE, fnum));
    flags(F_SYNC0, F_SYNC1, "Frame End with no frame open on VC0");
    send(csi2_short_pkt(2'd1, CSI2_DT_FE, 16'd0));
    flags(F_SYNC1, F_SYNC0, "Frame End with no frame open on VC1");
    send(line_pkt(2'd1));
    flags(F_SYNC1, F_SYNC0, "image line with no frame open on VC1");

    `uvm_info("FSYNC", "lost Frame End", UVM_LOW)
    frame_pkts(q, 2'd0);
    void'(q.pop_back());
    send_all(q);
    frame(frame_h);
    frame(frame_h);
    flags(F_SYNC0 | F_RECV, F_RES | F_LEVEL | F_DROP, "lost Frame End");

    `uvm_info("FSYNC", "staggered HDR capture", UVM_LOW)
    hdr_pkts(q, 1'b0);
    send_all(q);
    flags(F_RECV, F_SYNC0 | F_SYNC1 | F_RES | F_LEVEL | F_DROP, "staggered HDR capture");

    `uvm_info("FSYNC", "lead Frame Start lost", UVM_LOW)
    hdr_pkts(q, 1'b0);
    void'(q.pop_front());
    send_all(q);
    flags(F_SYNC0, F_SYNC1 | F_RECV | F_RES, "lead Frame Start lost");

    `uvm_info("FSYNC", "lag Frame Start lost", UVM_LOW)
    hdr_pkts(q, 1'b0);
    q.delete(2);
    send_all(q);
    flags(F_SYNC1, F_SYNC0 | F_RECV, "lag Frame Start lost");
    hdr_pkts(q, 1'b0);
    send_all(q);
    flags(F_RECV, F_SYNC0 | F_SYNC1 | F_RES, "captures after the lost lag Frame Start");

    `uvm_info("FSYNC", "lag Frame End lost", UVM_LOW)
    hdr_pkts(q, 1'b0);
    void'(q.pop_back());
    send_all(q);
    hdr_pkts(q, 1'b0);
    send_all(q);
    flags(F_SYNC1, F_SYNC0, "lag Frame End lost");
    hdr_pkts(q, 1'b0);
    send_all(q);
    hdr_pkts(q, 1'b0);
    send_all(q);
    flags(F_RECV, F_SYNC0 | F_SYNC1 | F_RES, "captures after the lost lag Frame End");

    `uvm_info("FSYNC", "frame that never closes, then core_enable = 0", UVM_LOW)
    frame(frame_h);
    frame_pkts(q, 2'd0);
    void'(q.pop_back());
    send_all(q);
    core_enable(1'b0);
    #(2000.0);
    core_enable(1'b1);
    flags(F_DROP, F_SYNC0 | F_RES, "frame ended by core_enable = 0");
    frame(frame_h);
    frame(frame_h);
    flags(F_RECV, F_SYNC0 | F_RES | F_DROP, "frames after core_enable = 0");

    `uvm_info("FSYNC", "frame that never closes, then soft_reset", UVM_LOW)
    frame_pkts(q, 2'd0);
    void'(q.pop_back());
    send_all(q);
    flags(F_RECV, F_SYNC0 | F_DROP, "Frame Start ending the previous capture");
    soft_reset_pulse();
    // MAS 9.2: IRQ_STATUS is cleared once more after the reset.
    wr(env.ral.irq_status, 32'h00FF_FFFF);
    flags('0, F_RECV | F_DROP | F_SYNC0, "frame ended by soft_reset");
    expect_reg(env.ral.frame_count, 32'h0, "after soft_reset");
    frame(frame_h);
    frame(frame_h);
    flags(F_RECV, F_SYNC0 | F_RES | F_DROP, "frames after soft_reset");
  endtask

endclass
