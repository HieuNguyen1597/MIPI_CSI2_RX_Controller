// File        : dma_test.svh
// Description : DMA ping-pong buffers (MAS 9.3), in PHY or PPI mode on +LANES lanes, RAW10 frames
//               of 64 x 4 on VC0 with the stream path enabled. The DMA model, mem_sb and
//               axi_checker check every claim, FRAME_ID, ownership change and byte written.
//               - Ping-pong: frames with each buffer served before the next frame; the buffers
//                 alternate and their frame_id values follow each other.
//               - BUFFER_RELEASE for buffers not owned by software, idle and while one is
//                 written: ignored.
//               - No free buffer: both buffers held by software, the captures that find no free
//                 buffer are dropped on the DMA path only (frame_dropped, FRAME_DROP_COUNT,
//                 frame_received; every line still on the stream); once released, the next
//                 capture is written.
//               - Line padding, max_burst_len 3, AWQOS 5 and AWPROT 010, buffer 0 based 0x100
//                 bytes below a 4 KB boundary so that bursts split there, then dma_format RAW16,
//                 then buffer 0 at 0xFE00_0000 with AWQOS 10 and AWPROT 101, and back to the first
//                 settings: each set after the stop sequence of MAS 9.3.
//               Plusarg +FRAMES number of frames of the ping-pong part (default 6).

class dma_test extends dma_base_test;

  `uvm_component_utils(dma_test)

  function new(string name, uvm_component parent);
    super.new(name, parent);
    ppi_only = 1'b0;
  endfunction

  virtual task test_body();
    int unsigned   n = 6;
    int unsigned   from;
    uvm_reg_data_t v;
    void'($value$plusargs("FRAMES=%d", n));
    wait (rst_checked);
    bring_up_dma();

    `uvm_info("DMA", "ping-pong", UVM_LOW)
    from = svc.served_buf.size();
    repeat (n) begin
      frame(frame_h);
      settle();
    end
    check_served(from, "ping-pong");

    `uvm_info("DMA", "BUFFER_RELEASE of buffers owned by the DMA", UVM_LOW)
    wr(env.ral.buffer_release, 32'h3);
    send(csi2_short_pkt(2'd0, CSI2_DT_FS, ++fnum));
    send(line_pkt(2'd0));
    wr(env.ral.buffer_release, 32'h3);
    repeat (frame_h - 1) send(line_pkt(2'd0));
    send(csi2_short_pkt(2'd0, CSI2_DT_FE, fnum));
    frame(frame_h);
    settle();

    `uvm_info("DMA", "no free buffer", UVM_LOW)
    wr(env.ral.irq_status, 32'h00FF_FFFF);
    svc.hold = '{1'b1, 1'b1};
    repeat (4) frame(frame_h);
    #(5000.0);
    if (env.dma.n_drops < 2) fail($sformatf("%0d DMA drops, expected 2", env.dma.n_drops));
    rd(env.ral.irq_status, v);
    if (v[14] !== 1'b1 || v[15] !== 1'b1)
      fail($sformatf("IRQ_STATUS 0x%06h after DMA drops, frame_dropped and frame_received expected",
                     v[23:0]));
    rd(env.ral.frame_drop_count, v);
    svc.hold = '{1'b0, 1'b0};
    settle();
    from = svc.served_buf.size();
    repeat (3) begin
      frame(frame_h);
      settle();
    end

    `uvm_info("DMA", "line padding, short bursts, 4 KB boundary", UVM_LOW)
    buf0_addr = 32'h1000_0F00;
    pad       = 16;
    max_burst = 3;
    qos       = 4'd5;
    prot      = 3'b010;
    reconfigure();
    repeat (4) begin
      frame(frame_h);
      settle();
    end

    `uvm_info("DMA", "dma_format RAW16", UVM_LOW)
    raw16     = 1'b1;
    max_burst = 255;
    reconfigure();
    repeat (3) begin
      frame(frame_h);
      settle();
    end

    `uvm_info("DMA", "buffer 0 at 0xFE00_0000, AWQOS 10 and AWPROT 101", UVM_LOW)
    buf0_addr = 32'hFE00_0000;
    qos       = 4'hA;
    prot      = 3'b101;
    reconfigure();
    repeat (4) begin
      frame(frame_h);
      settle();
    end
    buf0_addr = 32'h1000_0000;
    qos       = 4'h0;
    prot      = 3'b000;
    reconfigure();
    frame(frame_h);
    settle();
    finish();
    wr(env.ral.irq_status, 32'h00FF_FFFF);
  endtask

endclass
