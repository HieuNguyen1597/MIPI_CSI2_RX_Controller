// File        : long_frame_test.svh
// Description : Long frames back to back, on +LANES lanes at +RATE Mb/s, with the stream path
//               enabled and the DMA path disabled.
//               - PHY mode: two RAW10 frames of 640 x 64.
//               - PPI mode: a RAW10 and a RAW12 frame of 2688 x 1520, the size of the reference
//                 sensor, with 300 ns of LP-11 between packets and 2 us between the frames.
//               A short frame then ends the last capture. Every line must reach the stream, with
//               no drop, no Line Buffer full and no resolution mismatch.

class long_frame_test extends ctrl_base_test;

  `uvm_component_utils(long_frame_test)

  function new(string name, uvm_component parent);
    super.new(name, parent);
    ppi_only = 1'b0;
  endfunction

  virtual task test_body();
    uvm_reg_data_t v;
    wait (rst_checked);
    frame_w = cfg.phy_mode ? 640 : 2688;
    frame_h = cfg.phy_mode ? 64 : 1520;
    `uvm_info("LONG", $sformatf("frames of %0d x %0d", frame_w, frame_h), UVM_LOW)
    bring_up('0, 1'b1);
    wr(env.ral.irq_status, 32'h00FF_FFFF);
    send_frame(CSI2_DT_RAW10);
    send_frame(cfg.phy_mode ? CSI2_DT_RAW10 : CSI2_DT_RAW12);
    #(3000.0);
    rd(env.ral.irq_status, v);
    if (v[12] !== 1'b0 || v[20] !== 1'b0)
      fail($sformatf("IRQ_STATUS 0x%06h after the long frames", v[23:0]));
    frame_w = 64;
    frame(4);
    #(5000.0);
    expect_reg(env.ral.frame_count, 32'd2, "after the long frames");
    expect_reg(env.ral.frame_drop_count, 32'd0, "after the long frames");
  endtask

  local task send_frame(logic [5:0] dt);
    csi2_tx_frame_seq seq = csi2_tx_frame_seq::type_id::create("frame_seq");
    seq.frame_num    = ++fnum;
    seq.dt           = dt;
    seq.width        = frame_w;
    seq.height       = frame_h;
    seq.gap_ns       = 300.0;
    seq.frame_gap_ns = 2000.0;
    seq.start(env.csi2_tx.sqr);
  endtask

endclass
