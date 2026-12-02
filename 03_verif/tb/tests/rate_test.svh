// File        : rate_test.svh
// Description : Line rate of +RATE Mb/s, in PHY or PPI mode on +LANES lanes, with the stream path
//               enabled and the DMA path disabled. Frames of 8 lines of 2688 pixels, the width of
//               the reference sensor, sent with 300 ns of LP-11 between packets: two RAW10 frames
//               and one RAW12 frame, then a short frame that ends the last capture. Every line
//               must reach the stream, with no drop and no Line Buffer full; the stream runs at
//               550 MHz, faster than the link, so the line rate alone is tested.
//               ppi_checker compares the PPI with the bursts sent.

class rate_test extends ctrl_base_test;

  `uvm_component_utils(rate_test)

  localparam int unsigned WIDTH = 2688;
  localparam int unsigned LINES = 8;

  function new(string name, uvm_component parent);
    super.new(name, parent);
    ppi_only = 1'b0;
    frame_w  = WIDTH;
    frame_h  = LINES;
  endfunction

  virtual task test_body();
    uvm_reg_data_t v;
    wait (rst_checked);
    `uvm_info("RATE", $sformatf("%0d Mb/s on %0d lanes", cfg.tx.rate_mbps, lanes), UVM_LOW)
    bring_up('0, 1'b1);
    wr(env.ral.irq_status, 32'h00FF_FFFF);
    send_frame(CSI2_DT_RAW10);
    send_frame(CSI2_DT_RAW10);
    send_frame(CSI2_DT_RAW12);
    frame_w = 64;
    frame(4);
    #(5000.0);
    // In linear mode a capture ends at the next Frame Start: three have ended.
    expect_reg(env.ral.frame_count, 32'd3, "after the frames");
    expect_reg(env.ral.frame_drop_count, 32'd0, "after the frames");
    rd(env.ral.irq_status, v);
    if (v[12] !== 1'b0) fail($sformatf("IRQ_STATUS 0x%06h: line_buffer_full", v[23:0]));
  endtask

  local task send_frame(logic [5:0] dt);
    csi2_tx_frame_seq seq = csi2_tx_frame_seq::type_id::create("frame_seq");
    seq.frame_num    = ++fnum;
    seq.dt           = dt;
    seq.width        = WIDTH;
    seq.height       = LINES;
    seq.gap_ns       = 300.0;
    seq.frame_gap_ns = 1000.0;
    seq.start(env.csi2_tx.sqr);
  endtask

endclass
