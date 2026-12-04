// File        : fmtbridge_test.svh
// Description : Reaction of the core to a Format Bridge overflow, in PPI mode on +LANES lanes,
//               RAW10 frames of 256 x 8 on VC0 with the DMA path disabled and TREADY high.
//               fb_overflow can only occur when a path is enabled on the one cycle of a line-end
//               flush while its output FIFO is full (MAS 6.10); that cycle cannot be aimed at
//               from the ports, since the write that enables the path crosses from lite_aclk to
//               sys_clk. The test therefore applies one-cycle pulses of the fb_overflow output of
//               Format Bridge inside the core:
//               - during a line of a frame: IRQ_STATUS.fmtbridge_overflow, the capture dropped as
//                 for a global error (frame_dropped, FRAME_DROP_COUNT), abort beats on both TIDs,
//                 the rest of the frame not sent, and the next frame received whole;
//               - between two frames, with the last capture still open: the same;
//               - while waiting for a lead Frame Start after a drop: the flag only.
//               irq_checker checks the flags and counters against the control model, stream_sb
//               the stream.

class fmtbridge_test extends ctrl_base_test;

  `uvm_component_utils(fmtbridge_test)

  localparam logic [23:0] F_FBOVF = 24'h40_0000;
  localparam logic [23:0] F_DROP  = 24'h00_4000;

  function new(string name, uvm_component parent);
    super.new(name, parent);
    frame_w = 256;
    frame_h = 8;
  endfunction

  virtual task test_body();
    uvm_reg_data_t d0, d1;
    wait (rst_checked);
    env.ctrl_model.fbovf_ok = 1'b1;
    bring_up('0, 1'b1);
    frame(frame_h);
    wr(env.ral.irq_status, 32'h00FF_FFFF);

    `uvm_info("FMTBRIDGE", "overflow during a line", UVM_LOW)
    rd(env.ral.frame_drop_count, d0);
    fork
      frame(frame_h);
      begin
        #(6000.0);
        tap_vif.preset(CSI2RX_PRESET_FB_OVERFLOW, '0);
      end
    join
    repeat (2) frame(frame_h);
    flags(F_FBOVF | F_DROP, '0, "overflow during a line");
    rd(env.ral.frame_drop_count, d1);
    if (d1 != d0 + 1) fail($sformatf("FRAME_DROP_COUNT %0d after %0d, one drop expected", d1, d0));

    `uvm_info("FMTBRIDGE", "overflow between frames", UVM_LOW)
    #(2000.0);
    tap_vif.preset(CSI2RX_PRESET_FB_OVERFLOW, '0);
    #(2000.0);
    repeat (2) frame(frame_h);
    flags(F_FBOVF | F_DROP, '0, "overflow between frames");

    `uvm_info("FMTBRIDGE", "overflow while waiting for a lead Frame Start", UVM_LOW)
    #(2000.0);
    tap_vif.preset(CSI2RX_PRESET_FB_OVERFLOW, '0);
    #(2000.0);
    tap_vif.preset(CSI2RX_PRESET_FB_OVERFLOW, '0);
    #(2000.0);
    repeat (2) frame(frame_h);
    flags(F_FBOVF | F_DROP, '0, "overflow while waiting for a lead Frame Start");
  endtask

endclass
