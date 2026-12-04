// File        : metadata_test.svh
// Description : Metadata records and embedded data (MAS 6.11, 9.3), in PHY or PPI mode on +LANES
//               lanes, metadata_dt 0x12 with capture and extraction enabled, frames of 64 x 4 on
//               VC0. mem_sb compares every record and the embedded payload written from offset
//               0x80 with the DMA model; the buffer service writes the 3A fields at 0x28 to 0x5F,
//               which the DMA never writes.
//               - DMA path disabled: frames with embedded lines raise neither buffer_overflow nor
//                 BUFFER_STATUS.meta_overflow.
//               - Extraction descriptors of every length 0 to 7 (above 4 taken as 4), at offsets
//                 inside a line, across its end and on a line that does not exist;
//                 EMB_EXTRACT_VC0_VALm and EMBEDDED_DATA_INFO_VC0 after each frame; embedded
//                 lines whose length is not a multiple of 4.
//               - Record fields: fnum_err after a frame number that skips, height_mismatch,
//                 width_mismatch, metadata_record_id changed between frames.
//               - Memory stalled while the embedded lines of a frame arrive: payload is lost
//                 upstream, meta_overflow and buffer_overflow are set, err_summary.meta_overflow
//                 is set in the record, and the buffer is still released as SW_OWNED_VALID.

class metadata_test extends dma_base_test;

  `uvm_component_utils(metadata_test)

  function new(string name, uvm_component parent);
    super.new(name, parent);
    ppi_only  = 1'b0;
    meta_en   = 1'b1;
    meta_size = 32'h0000_0800;
    axis_on   = 1'b0;
  endfunction

  protected virtual function void setup_vseq(csi2rx_bringup_vseq v);
    super.setup_vseq(v);
    env.ral.metadata_dt_config.emb_extract_en.set(1);
  endfunction

  virtual task test_body();
    uvm_reg_data_t v;
    // The stall lasts until the three embedded lines of 512 bytes have been sent.
    realtime       stall_ns = 3 * (512.0 / lanes * 8000.0 / cfg.tx.rate_mbps + 1500.0) + 2000.0;
    wait (rst_checked);
    bring_up_dma();

    `uvm_info("META", "DMA path disabled", UVM_LOW)
    env.ral.dma_control.dma_enable.set(0);
    env.ral.dma_control.dma_start.set(0);
    wr(env.ral.dma_control, env.ral.dma_control.get());
    wr(env.ral.irq_status, 32'h00FF_FFFF);
    repeat (3) emb_frame(frame_h, 2, 64);
    flags('0, 24'h00_2000, "embedded lines with the DMA path disabled");
    rd(env.ral.buffer_status, v);
    if (v[18] !== 1'b0) fail("meta_overflow set with the DMA path disabled");
    svc.dma_restart();

    `uvm_info("META", "extraction descriptors", UVM_LOW)
    for (int unsigned len = 0; len < 8; len++) begin
      extract_cfg(0, 0, 2 + len, len);
      extract_cfg(1, 1, 22 - len, 7 - len);
      emb_frame(frame_h, 2, (len % 2 == 0) ? 24 : 22);
      #(3000.0);
      check_published(2, 6);
      settle();
    end
    extract_cfg(0, 5, 0, 4);
    emb_frame(frame_h, 2, 24);
    #(3000.0);
    check_published(2, 6);
    settle();

    `uvm_info("META", "record fields", UVM_LOW)
    emb_frame(frame_h, 1, 40, 16'(fnum + 5));
    settle();
    emb_frame(frame_h - 1, 1, 40);
    settle();
    frame(frame_h, -1, 5);
    settle();
    record_id = 32'hA5A5_0002;
    wr(env.ral.metadata_record_id, record_id);
    emb_frame(frame_h, 3, 16);
    settle();
    wr(env.ral.irq_status, 32'h00FF_FFFF);

    `uvm_info("META", "memory stalled during the embedded lines", UVM_LOW)
    env.dma.loss_may = 1'b1;
    fork
      emb_frame(frame_h, 3, 512);
      begin
        #(500.0);
        cfg.mem.stall(stall_ns);
      end
    join
    env.dma.loss_may = 1'b0;
    frame(frame_h);
    settle();
    rd(env.ral.buffer_status, v);
    if (v[18] !== 1'b1) fail("meta_overflow not set after the memory stall");
    flags(24'h00_2000, '0, "memory stalled during the embedded lines");
    check_lost_record();
    finish();
  endtask

  // A slot not built has no register in the register model.
  protected task extract_cfg(int s, int unsigned line_idx, int unsigned off, int unsigned len);
    uvm_reg rg;
    if (s >= int'(cfg.dut.n_extract)) return;
    rg = (s == 0) ? env.ral.emb_extract_cfg0 : env.ral.emb_extract_cfg1;
    wr(rg, {8'(line_idx), 8'(off >> 8), 8'(off), 5'd0, 3'(len)});
  endtask

  // EMBEDDED_DATA_INFO_VC0 and EMB_EXTRACT_VC0_VALm of the frame just closed.
  protected task check_published(int unsigned lines, int unsigned words);
    expect_reg(env.ral.embedded_data_info_vc0, {8'd0, 8'(lines), 16'(words * lines)},
               "after a frame with embedded lines");
    if (cfg.dut.n_extract > 0)
      expect_reg(env.ral.emb_extract_vc0_val0, env.dma.extract_val(0, 0), "after the frame");
    if (cfg.dut.n_extract > 1)
      expect_reg(env.ral.emb_extract_vc0_val1, env.dma.extract_val(0, 1), "after the frame");
  endtask

  // The record of the frame written during the stall carries err_summary.meta_overflow.
  protected function void check_lost_record();
    for (int b = 0; b < 2; b++) begin
      csi2rx_dma_cap c = env.dma.cap[b];
      if (c != null && c.lines[0] != 0 && c.kind.exists(c.meta_base(0) + 2) &&
          c.kind[c.meta_base(0) + 2] == 2) begin
        logic [31:0] w0 = env.axi4.mem.read_word(c.meta_base(0));
        if (w0[20] !== 1'b1)
          fail($sformatf("%s: err_summary 0x%02h, meta_overflow expected", c.name(), w0[20:16]));
        return;
      end
    end
    fail("no buffer holds the frame written during the memory stall");
  endfunction

endclass
