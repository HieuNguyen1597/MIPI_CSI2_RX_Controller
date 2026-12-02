// File        : dma_stop_test.svh
// Description : Stop and restart of the DMA path (MAS 9.3), in PPI mode on +LANES lanes, RAW10
//               frames of 64 x 4 on VC0 with the stream path enabled.
//               - dma_start cleared during a frame: the capture being written is completed, the
//                 next captures claim no buffer and are not dropped; dma_busy falls; dma_enable
//                 cleared; new buffer addresses and line padding; restart.
//               - A frame that never ends: dma_busy stays 1 for the bounded wait, dma_abort ends
//                 the capture (SW_OWNED_ERROR), then dma_enable and dma_abort are cleared and the
//                 path is restarted.
//               - full_reset with dma_busy 0: every buffer HW_OWNED, the registers at their reset
//                 values, then the bring-up of MAS 9.1 again; the first capture is claimed into
//                 buffer 0 with frame_id 1.

class dma_stop_test extends dma_base_test;

  `uvm_component_utils(dma_stop_test)

  function new(string name, uvm_component parent);
    super.new(name, parent);
  endfunction

  virtual task test_body();
    bit            aborted;
    int unsigned   n;
    uvm_reg_data_t v;
    wait (rst_checked);
    bring_up_dma();
    repeat (2) begin
      frame(frame_h);
      settle();
    end

    `uvm_info("DMA_STOP", "dma_start cleared during a frame", UVM_LOW)
    send(csi2_short_pkt(2'd0, CSI2_DT_FS, ++fnum));
    send(line_pkt(2'd0));
    set_start(1'b0);
    repeat (frame_h - 1) send(line_pkt(2'd0));
    send(csi2_short_pkt(2'd0, CSI2_DT_FE, fnum));
    n = env.dma.n_claims;
    repeat (2) frame(frame_h);
    settle();
    if (env.dma.n_claims != n || env.dma.n_drops != 0)
      fail("claim or DMA drop with dma_start cleared");
    svc.dma_stop(aborted);
    if (aborted) fail("dma_busy still 1 after the stop with every capture ended");
    buf0_addr = 32'h1020_0000;
    buf1_addr = 32'h1000_0000;
    pad       = 8;
    reconfigure();
    repeat (3) begin
      frame(frame_h);
      settle();
    end

    `uvm_info("DMA_STOP", "frame that never ends", UVM_LOW)
    send(csi2_short_pkt(2'd0, CSI2_DT_FS, ++fnum));
    repeat (frame_h) send(line_pkt(2'd0));
    #(5000.0);
    svc.busy_ns = 20_000.0;
    svc.dma_stop(aborted);
    if (!aborted) fail("dma_busy fell with a capture still open");
    send(csi2_short_pkt(2'd0, CSI2_DT_FE, fnum));
    settle();
    #(env.dma.drain_ns + 1000.0);
    svc.dma_restart();
    repeat (2) begin
      frame(frame_h);
      settle();
    end
    finish();

    `uvm_info("DMA_STOP", "full_reset with dma_busy 0", UVM_LOW)
    svc.dma_stop(aborted);
    if (aborted) fail("dma_busy still 1 before full_reset");
    svc.stop();
    wait (!svc.is_running());
    clock(1'b0);
    fork
      check_phy_rst_pulse("full_reset");
      wr(env.ral.core_config, 32'h4);
    join
    #(5000.0);
    expect_reg(env.ral.buffer_ownership, 32'h0, "after full_reset");
    expect_reg(env.ral.frame_id, 32'h0, "after full_reset");
    buf0_addr = 32'h1000_0000;
    buf1_addr = 32'h1010_0000;
    pad       = 0;
    bring_up_dma();
    n = env.dma.n_claims;
    frame(frame_h);
    if (env.dma.cap[0] == null || env.dma.cap[0].n != n + 1 || env.dma.cap[0].fid != 14'd1)
      fail("first capture after full_reset not in buffer 0 with frame_id 1");
    rd(env.ral.dma_status, v);
    repeat (2) begin
      frame(frame_h);
      settle();
    end
    finish();
  endtask

endclass
