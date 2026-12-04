// File        : csi2rx_dma_vseq.svh
// Description : Buffer service of MAS 9.3, run in the background while frames are received.
//               Every poll_ns it reads BUFFER_OWNERSHIP; for each buffer owned by software, and
//               not held by the test, it:
//               - reads FRAME_ID and checks that the record of a channel of the buffer (word 1)
//                 carries its frame_id, for a buffer released as SW_OWNED_VALID;
//               - writes the 3A fields at offsets 0x28 to 0x5F of both metadata areas, as
//                 software does while it owns the buffer;
//               - after release_ns writes its bit of BUFFER_RELEASE and reads BUFFER_OWNERSHIP
//                 until the buffer is HW_OWNED again.
//               stop() ends the service after the current poll. dma_stop() is the stop sequence
//               of MAS 9.3: dma_start cleared, dma_busy polled for at most busy_ns, dma_abort set
//               if the path is still busy, then dma_enable and dma_abort cleared.

class csi2rx_dma_vseq extends csi2rx_base_vseq;

  `uvm_object_utils(csi2rx_dma_vseq)

  realtime     poll_ns    = 2000.0;
  realtime     release_ns = 1000.0;
  realtime     busy_ns    = 50_000.0;
  bit          hold [2];
  // Buffers served: buffer index, state read and frame_id.
  int unsigned served_buf [$];
  logic [1:0]  served_state [$];
  logic [13:0] served_fid [$];
  int unsigned n_bad;

  local bit    stop_req;
  local bit    running;

  function new(string name = "csi2rx_dma_vseq");
    super.new(name);
  endfunction

  function void stop();
    stop_req = 1'b1;
  endfunction

  function bit is_running();
    return running;
  endfunction

  task body();
    uvm_reg_data_t v;
    running  = 1'b1;
    stop_req = 1'b0;
    while (!stop_req) begin
      rd(ral.buffer_ownership, v);
      for (int b = 0; b < 2; b++) begin
        logic [1:0] s = v[2 * b +: 2];
        if ((s == 2'b01 || s == 2'b10) && !hold[b]) serve(b, s);
      end
      #(poll_ns);
    end
    running = 1'b0;
  endtask

  // One buffer owned by software, in state s.
  task serve(int b, logic [1:0] s);
    uvm_reg_data_t   v;
    logic [13:0]     fid;
    csi2rx_dma_cap   c = env.dma.cap[b];
    bit              found = 1'b0;
    rd(ral.frame_id, v);
    fid = (b == 0) ? v[13:0] : v[29:16];
    served_buf.push_back(b);
    served_state.push_back(s);
    served_fid.push_back(fid);
    `uvm_info("DMA_SVC", $sformatf("buffer %0d %s, frame_id %0d", b,
                                   s == 2'b01 ? "SW_OWNED_VALID" : "SW_OWNED_ERROR", fid), UVM_LOW)
    if (c != null) begin
      for (int x = 0; x < 2; x++)
        if (c.joined[x] && env.axi4.mem.read_word(c.meta_base(x) + 4) === {18'd0, fid})
          found = 1'b1;
      if (s == 2'b01 && !found) begin
        n_bad++;
        `uvm_error("DMA_SVC", $sformatf("buffer %0d: no record carries frame_id %0d", b, fid))
      end
      for (int x = 0; x < 2; x++)
        for (longint unsigned a = c.meta_base(x) + 64'h28; a < c.meta_base(x) + 64'h60; a += 4)
          env.axi4.mem.write_word(a, 32'(a) ^ 32'h3A3A_3A3A);
    end
    #(release_ns);
    wr(ral.buffer_release, uvm_reg_data_t'(1) << b);
    for (int k = 0; k < 20; k++) begin
      rd(ral.buffer_ownership, v);
      if (v[2 * b +: 2] == 2'b00) return;
      #(200.0);
    end
    n_bad++;
    `uvm_error("DMA_SVC", $sformatf("buffer %0d still owned by software after its release", b))
  endtask

  task dma_stop(output bit aborted);
    uvm_reg_data_t v;
    bit            ok;
    aborted = 1'b0;
    ral.dma_control.dma_start.set(0);
    update_reg(ral.dma_control);
    poll(ral.dma_status.dma_busy, 0, busy_ns, 500.0, v, ok);
    if (!ok) begin
      aborted = 1'b1;
      ral.dma_control.dma_abort.set(1);
      update_reg(ral.dma_control);
      poll(ral.dma_status.dma_busy, 0, busy_ns, 500.0, v, ok);
      if (!ok) begin
        n_bad++;
        `uvm_error("DMA_SVC", "dma_busy still 1 after dma_abort")
      end
    end
    ral.dma_control.dma_enable.set(0);
    ral.dma_control.dma_abort.set(0);
    update_reg(ral.dma_control);
  endtask

  // Restart after dma_stop(), with the configuration in the register model.
  task dma_restart();
    ral.dma_control.dma_enable.set(1);
    ral.dma_control.dma_start.set(1);
    update_reg(ral.dma_control);
  endtask

endclass
