// File        : param_test.svh
// Description : The data paths in the parameter set of the build (MAS chapter 5), in PPI mode on
//               +LANES lanes, with the stream path and the DMA path enabled:
//               - PROTOCOL_CONFIG.max_lanes and DMA_ATTR.max_outstanding read the parameters;
//               - frames of 200 x 6 RAW10 with two embedded lines each, metadata capture and
//                 every extraction slot built; the RAW lines and the records (7 + N_EXTRACT
//                 words) cross several bursts when MAX_BURST_BEATS is small;
//               - generic short packets up to SP_FIFO_DEPTH, read out after each group;
//               - the DMA path reconfigured for RAW16 with line padding, more frames;
//               - an ISP that stalls TREADY, so that the stream FIFOs fill.
//               stream_sb, mem_sb, axi_checker, irq_checker and reg_sb check the results. The
//               regression runs it, with bringup_test, csr_test and random_test, in each legal
//               configuration of configs.list.

class param_test extends dma_base_test;

  `uvm_component_utils(param_test)

  function new(string name, uvm_component parent);
    super.new(name, parent);
    frame_w   = 200;
    frame_h   = 6;
    meta_en   = 1'b1;
    meta_size = 32'h0000_0800;
  endfunction

  protected virtual function void setup_vseq(csi2rx_bringup_vseq v);
    super.setup_vseq(v);
    env.ral.metadata_dt_config.emb_extract_en.set(1);
  endfunction

  virtual task test_body();
    axis_pkg::axis_sink sink = env.axis.sink;
    int unsigned        n_gsp;
    wait (rst_checked);
    `uvm_info("PARAM", cfg.dut.convert2string(), UVM_LOW)
    env.ctrl_model.lbfull_ok = 1'b1;
    check_readback();
    bring_up_dma();
    for (int s = 0; s < 2; s++)
      if (s < int'(cfg.dut.n_extract))
        wr((s == 0) ? env.ral.emb_extract_cfg0 : env.ral.emb_extract_cfg1,
           {8'(s), 8'd0, 8'(4 * s + 2), 5'd0, 3'd4});

    `uvm_info("PARAM", "RAW10 frames with embedded lines", UVM_LOW)
    repeat (3) emb_frame(frame_h, 2, 40);
    settle();

    n_gsp = (cfg.dut.sp_fifo_depth < 4) ? cfg.dut.sp_fifo_depth : 4;
    `uvm_info("PARAM", $sformatf("%0d generic short packets", n_gsp), UVM_LOW)
    repeat (n_gsp) send(csi2_short_pkt(2'd0, 6'(8 + $urandom_range(7)), 16'($urandom())));
    #(3000.0);
    drain_gsp();

    `uvm_info("PARAM", "DMA path in RAW16 with line padding", UVM_LOW)
    raw16 = 1'b1;
    pad   = 16;
    reconfigure();
    repeat (2) emb_frame(frame_h, 1, 24);
    settle();

    `uvm_info("PARAM", "ISP stalling TREADY", UVM_LOW)
    sink.high_max = 4;
    sink.low_max  = 4;
    sink.set_mode(axis_pkg::AXIS_READY_BURST);
    repeat (2) frame(frame_h);
    sink.set_mode(axis_pkg::AXIS_READY_ON);
    settle();
    finish();
  endtask

  // Fields that read a parameter of the build.
  local task check_readback();
    uvm_reg_data_t v;
    rd(env.ral.protocol_config, v);
    if (v[9:8] !== 2'(csi2rx_reg_pkg::lane_code(cfg.dut.max_lanes)))
      fail($sformatf("PROTOCOL_CONFIG.max_lanes %0d with MAX_LANES %0d", v[9:8],
                     cfg.dut.max_lanes));
    rd(env.ral.dma_attr, v);
    if (v[22:16] !== 7'(cfg.dut.max_outstanding))
      fail($sformatf("DMA_ATTR.max_outstanding %0d with MAX_OUTSTANDING %0d", v[22:16],
                     cfg.dut.max_outstanding));
  endtask

endclass
