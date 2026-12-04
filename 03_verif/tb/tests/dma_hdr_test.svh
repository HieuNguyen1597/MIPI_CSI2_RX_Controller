// File        : dma_hdr_test.svh
// Description : Staggered HDR on the DMA path (MAS 6.15, 9.3), in PPI mode on +LANES lanes, VC0
//               lead and VC1 lag, RAW10, stream path enabled. Each capture starts with the lead
//               Frame Start and its first line, then the lines of the two channels alternate;
//               the lead Frame End comes before the last lag lines. The next capture starts
//               before the lag frame of the previous one has ended, so both buffers are written
//               at the same time. The DMA model and mem_sb check that the Long and the Short
//               frame of each capture are in the same buffer, in the RAW region and metadata area
//               of their channel, with the same frame_id.
//               Plusargs: +FRAME_W, +FRAME_H frame size (default 64 x 8), +CAPTURES number of
//               captures (default 6). The buffers are sized for the frame.

class dma_hdr_test extends dma_base_test;

  `uvm_component_utils(dma_hdr_test)

  int unsigned n_cap = 6;

  function new(string name, uvm_component parent);
    super.new(name, parent);
    frame_h = 8;
  endfunction

  function void build_phase(uvm_phase phase);
    longint unsigned stride, size;
    super.build_phase(phase);
    void'($value$plusargs("FRAME_W=%d", frame_w));
    void'($value$plusargs("FRAME_H=%d", frame_h));
    void'($value$plusargs("CAPTURES=%d", n_cap));
    stride    = (frame_w * 5 / 4 + 7) / 8 * 8;
    size      = (stride * frame_h + 4095) / 4096 * 4096;
    buf_size  = 32'(size);
    buf1_addr = 32'(longint'(buf0_addr) + 2 * (size + meta_size) + 32'h0001_0000);
  endfunction

  virtual task test_body();
    csi2_pkt q_prev [$], q_next [$];
    wait (rst_checked);
    bring_up_dma();
    hdr_pkts(q_prev, 1'b0, frame_h, 1);
    send_until_lead_fe(q_prev);
    for (int unsigned i = 1; i < n_cap; i++) begin
      hdr_pkts(q_next, 1'b0, frame_h, 1);
      settle();
      // Lead Frame Start and first line of the next capture, then the end of the lag frame.
      repeat (2) send(q_next.pop_front());
      send_all(q_prev);
      send_until_lead_fe(q_next);
      q_prev = q_next;
    end
    send_all(q_prev);
    settle();
    set_start(1'b0);
    if (env.dma.n_valid < n_cap - 1)
      fail($sformatf("%0d buffers valid, %0d captures sent", env.dma.n_valid, n_cap));
  endtask

  // Sends the packets of q up to the Frame End of VC0, which are removed from q.
  local task send_until_lead_fe(ref csi2_pkt q [$]);
    while (q.size() != 0) begin
      csi2_pkt p = q.pop_front();
      send(p);
      if (p.vc == 2'd0 && p.dt == CSI2_DT_FE) return;
    end
  endtask

endclass
