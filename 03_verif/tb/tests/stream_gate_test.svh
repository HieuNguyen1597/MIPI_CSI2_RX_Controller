// File        : stream_gate_test.svh
// Description : Frame gate of the AXI4-Stream Master and the stream side of DMA drops, in PPI
//               mode on +LANES lanes, RAW10 frames of 64 x 4, with the DMA path running and the
//               buffer service of MAS 9.3 in the background:
//               - axis_enable cleared between two frames and set again before the next: one abort
//                 beat per TID, nothing of the frame sent meanwhile;
//               - axis_enable cleared after two lines of a frame and set again two lines later:
//                 the line in flight is closed by an abort beat or sent whole, the rest of the
//                 frame is not sent, and the stream resumes at the next Frame Start;
//               - staggered HDR with axis_enable set between the lead and the lag Frame Start:
//                 neither frame of that capture is sent, the lag frame needing the lead frame to
//                 pass; the next capture is sent whole;
//               - both buffers held by software, stream_follow_dma_drop 0: the captures dropped
//                 by the DMA are still sent on the stream;
//               - the same with stream_follow_dma_drop 1: the dropped captures are skipped on the
//                 stream, with no abort beat;
//               - stream_follow_dma_drop 1 with axis_enable 0 when the DMA drops a capture: the
//                 skip stays armed and discards the first capture after axis_enable is set
//                 again.
//               stream_sb compares the stream with the frame gate of the reference model; the
//               DMA model and mem_sb check the buffers.

class stream_gate_test extends dma_base_test;

  `uvm_component_utils(stream_gate_test)

  function new(string name, uvm_component parent);
    super.new(name, parent);
  endfunction

  virtual task test_body();
    csi2_pkt q [$];
    wait (rst_checked);
    bring_up_dma();
    frame(frame_h);
    settle();

    `uvm_info("GATE", "axis_enable cleared between frames", UVM_LOW)
    axis(1'b0);
    frame(frame_h);
    axis(1'b1);
    repeat (2) frame(frame_h);
    settle();

    `uvm_info("GATE", "axis_enable cleared during a frame", UVM_LOW)
    fnum++;
    send(csi2_short_pkt(2'd0, CSI2_DT_FS, fnum));
    repeat (2) send(line_pkt(2'd0));
    axis(1'b0);
    send(line_pkt(2'd0));
    axis(1'b1);
    send(line_pkt(2'd0));
    send(csi2_short_pkt(2'd0, CSI2_DT_FE, fnum));
    repeat (2) frame(frame_h);
    settle();

    `uvm_info("GATE", "axis_enable set between the lead and lag Frame Start", UVM_LOW)
    axis(1'b0);
    hdr_pkts(q, 1'b0);
    repeat (2) send(q.pop_front());
    axis(1'b1);
    send_all(q);
    hdr_pkts(q, 1'b0);
    send_all(q);
    frame(frame_h);
    settle();

    `uvm_info("GATE", "DMA drops, stream_follow_dma_drop 0", UVM_LOW)
    dma_drops();

    `uvm_info("GATE", "DMA drops, stream_follow_dma_drop 1", UVM_LOW)
    follow(1'b1);
    dma_drops();

    `uvm_info("GATE", "skip armed while axis_enable is 0", UVM_LOW)
    svc.hold = '{1'b1, 1'b1};
    repeat (2) frame(frame_h);
    axis(1'b0);
    frame(frame_h);
    svc.hold = '{1'b0, 1'b0};
    settle();
    axis(1'b1);
    repeat (3) frame(frame_h);
    settle();
    follow(1'b0);
    finish();
  endtask

  // Both buffers held: the first two captures are written, the next two dropped by the DMA.
  local task dma_drops();
    int unsigned n0 = env.dma.n_drops;
    svc.hold = '{1'b1, 1'b1};
    repeat (4) frame(frame_h);
    #(5000.0);
    if (env.dma.n_drops < n0 + 2)
      fail($sformatf("%0d DMA drops, expected 2", env.dma.n_drops - n0));
    svc.hold = '{1'b0, 1'b0};
    settle();
    repeat (2) frame(frame_h);
    settle();
  endtask

  // Before axis_enable is set, the lines sent so far have reached the AXI4-Stream Master.
  local task axis(bit v);
    if (v) #(3000.0);
    env.ral.stream_config.axis_enable.set(v);
    wr(env.ral.stream_config, env.ral.stream_config.get());
  endtask

  local task follow(bit v);
    env.ral.stream_config.stream_follow_dma_drop.set(v);
    wr(env.ral.stream_config, env.ral.stream_config.get());
  endtask

endclass
