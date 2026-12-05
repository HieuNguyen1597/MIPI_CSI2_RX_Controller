// File        : dma_base_test.svh
// Description : Base of the DMA tests: the bring-up of ctrl_base_test with the DMA path
//               configured and started at step 9, the buffer service of MAS 9.3 in the
//               background, and helpers:
//               - settle(): waits until no buffer is owned by software in the DMA model, that is
//                 until the service has returned every buffer released to it;
//               - finish(): clears dma_start and sends one more frame, which ends the last
//                 capture written, then waits for its buffer to be served;
//               - reconfigure(): finish(), stop sequence of MAS 9.3, new settings, restart;
//               - emb_frame(): a frame with embedded lines after its Frame Start;
//               - frame_head(), frame_tail(): a frame in two parts, around an event.
//               The buffers are 64 KB apart by default, with RAW regions of DMA_BUFFER_SIZE
//               bytes and metadata areas of META_AREA_SIZE bytes (MAS 6.15.3).
//               Plusargs: +MAX_BURST DMA_ATTR.max_burst_len (default 255); +AW_WAIT=<n> AWREADY
//               held low 0 to n cycles; +B_WAIT=<n> BVALID n to n + 8 cycles after the
//               last beat (defaults of axi4_cfg otherwise). With either of the last two, the DMA
//               model allows 100 us for a buffer to complete, and embedded payload lost
//               upstream unless the test clears slow_loss.

class dma_base_test extends ctrl_base_test;

  `uvm_component_utils(dma_base_test)

  csi2rx_dma_vseq svc;
  logic [31:0]    buf0_addr  = 32'h1000_0000;
  logic [31:0]    buf1_addr  = 32'h1010_0000;
  logic [31:0]    buf_size   = 32'h0001_0000;
  logic [31:0]    meta_size  = 32'h0000_0200;
  int unsigned    bpl;                  // 0: the bytes of one line of frame_w pixels
  int unsigned    pad;
  int unsigned    max_burst  = 255;
  logic [3:0]     qos;
  logic [2:0]     prot;
  bit             policy     = 1'b1;
  bit             raw16;
  bit             meta_en;
  logic [5:0]     meta_dt    = 6'h12;
  logic [31:0]    record_id  = 32'h5EC0_0001;
  bit             axis_on    = 1'b1;
  bit             slow_mem;
  bit             slow_loss  = 1'b1;     // allow the loss of embedded payload with slow_mem

  function new(string name, uvm_component parent);
    super.new(name, parent);
    dma_on = 1'b1;
  endfunction

  function void build_phase(uvm_phase phase);
    int unsigned n;
    super.build_phase(phase);
    void'($value$plusargs("MAX_BURST=%d", max_burst));
    if ($value$plusargs("AW_WAIT=%d", n)) begin
      cfg.mem.aw_wait_max = n;
      slow_mem            = 1'b1;
    end
    if ($value$plusargs("B_WAIT=%d", n)) begin
      cfg.mem.b_wait_min = n;
      cfg.mem.b_wait_max = n + 8;
      slow_mem           = 1'b1;
    end
  endfunction

  protected function int unsigned line_bytes();
    return raw16 ? 2 * frame_w : frame_w * 5 / 4;
  endfunction

  protected virtual function void setup_vseq(csi2rx_bringup_vseq v);
    v.buf0_addr           = buf0_addr;
    v.buf1_addr           = buf1_addr;
    v.buf_size            = buf_size;
    v.meta_area_size      = meta_size;
    v.bytes_per_line      = 16'((bpl != 0) ? bpl : (line_bytes() + 7) / 8 * 8);
    v.line_padding        = 8'(pad);
    v.dma_format          = raw16;
    v.err_frame_policy    = policy;
    v.metadata_capture_en = meta_en;
    v.metadata_dt         = meta_dt;
    v.metadata_record_id  = record_id;
    env.ral.dma_attr.max_burst_len.set(max_burst);
    env.ral.dma_attr.awqos.set(qos);
    env.ral.dma_attr.awprot.set(prot);
  endfunction

  protected task bring_up_dma(logic [23:0] irq_mask = '1);
    // A slow memory backs the metadata path up: embedded payload may be lost upstream, and
    // buffers take longer to complete.
    if (slow_mem) begin
      env.dma.loss_may = slow_loss;
      env.dma.done_ns  = 100_000.0;
    end
    bring_up(irq_mask, axis_on);
    svc     = csi2rx_dma_vseq::type_id::create("dma_service");
    svc.env = env;
    fork
      svc.start(null);
    join_none
    #(100.0);
  endtask

  protected task settle(realtime timeout_ns = 200_000.0);
    realtime t0 = $realtime;
    if (slow_mem) timeout_ns *= 5.0;
    while ($realtime - t0 < timeout_ns) begin
      if (!sw_owned()) begin
        #(3000.0);
        if (!sw_owned()) return;
      end
      #(1000.0);
    end
    fail($sformatf("buffers still owned by software after %0.1f us", timeout_ns / 1000.0));
  endtask

  protected function bit sw_owned();
    for (int b = 0; b < 2; b++)
      if (env.dma.st[b] inside {DMA_ST_SW_VALID, DMA_ST_SW_ERROR} && !svc.hold[b]) return 1'b1;
    return 1'b0;
  endfunction

  protected task set_start(bit v);
    env.ral.dma_control.dma_start.set(v);
    wr(env.ral.dma_control, env.ral.dma_control.get());
  endtask

  protected task finish();
    set_start(1'b0);
    frame(frame_h);
    settle();
  endtask

  // The last capture ended by finish(), the stop sequence, then the settings of this test
  // written with dma_enable at 0, and restart.
  protected task reconfigure();
    bit aborted;
    finish();
    svc.dma_stop(aborted);
    if (aborted) fail("DMA path still busy at the stop sequence");
    settle();
    setup_vseq(vseq);
    wr(env.ral.dma_buffer0_addr, buf0_addr);
    wr(env.ral.dma_buffer1_addr, buf1_addr);
    wr(env.ral.dma_buffer_size, buf_size);
    wr(env.ral.meta_area_size, meta_size);
    env.ral.line_pitch.bytes_per_line.set(vseq.bytes_per_line);
    env.ral.line_pitch.line_padding.set(vseq.line_padding);
    wr(env.ral.line_pitch, env.ral.line_pitch.get());
    wr(env.ral.dma_attr, env.ral.dma_attr.get());
    env.ral.dma_control.dma_format.set(raw16);
    env.ral.dma_control.err_frame_policy.set(policy);
    wr(env.ral.dma_control, env.ral.dma_control.get());
    svc.dma_restart();
  endtask

  // Frame Start, n_emb embedded lines of emb_len bytes, h image lines and Frame End on VC0.
  protected task emb_frame(int unsigned h, int unsigned n_emb, int unsigned emb_len,
                           logic [15:0] num = '0);
    csi2_pkt q [$];
    frame_pkts(q, 2'd0, h);
    if (num != '0) begin
      q[0].data = num;
      q[q.size() - 1].data = num;
      fnum = num;
    end
    for (int unsigned k = 0; k < n_emb; k++)
      q.insert(1 + k, csi2_long_pkt(2'd0, meta_dt, rand_bytes(emb_len)));
    send_all(q);
  endtask

  // Frame Start with the next frame number and lines lines on VC0, and lines lines with the
  // Frame End: the two halves of a frame around an event.
  protected task frame_head(int unsigned lines);
    send(csi2_short_pkt(2'd0, CSI2_DT_FS, ++fnum));
    repeat (lines) send(line_pkt(2'd0));
  endtask

  protected task frame_tail(int unsigned lines);
    repeat (lines) send(line_pkt(2'd0));
    send(csi2_short_pkt(2'd0, CSI2_DT_FE, fnum));
  endtask

  // The buffers served since served_from, in order, must alternate and carry frame_id values
  // that follow each other.
  protected function void check_served(int unsigned served_from, string what);
    for (int unsigned i = served_from + 1; i < svc.served_buf.size(); i++) begin
      if (svc.served_buf[i] == svc.served_buf[i - 1])
        fail($sformatf("%s: buffer %0d served twice in a row", what, svc.served_buf[i]));
      if (svc.served_fid[i] != 14'(svc.served_fid[i - 1] + 14'd1))
        fail($sformatf("%s: frame_id %0d after %0d", what, svc.served_fid[i],
                       svc.served_fid[i - 1]));
    end
  endfunction

  function void report_phase(uvm_phase phase);
    super.report_phase(phase);
    if (svc != null)
      `uvm_info(get_type_name(), $sformatf("%0d buffers served", svc.served_buf.size()), UVM_LOW)
  endfunction

endclass
