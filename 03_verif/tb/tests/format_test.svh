// File        : format_test.svh
// Description : Output formats of the stream path, in PHY or PPI mode on +LANES lanes, with the
//               DMA path disabled and TREADY high. For each value of stream_format and
//               dma_format, written between frames (stream_format with axis_enable at 0):
//               - a RAW10 frame whose lines have whole pixel units and every remainder of the
//                 5-byte unit, down to lines of 1 to 4 bytes;
//               - a RAW12 frame with whole units and both remainders of the 3-byte unit;
//               a line with a partial unit ends with TUSER[1] (err_wc_align), and in native
//               format a line of an odd number of bytes ends on a beat with TKEEP 01.
//               Then a staggered HDR capture on VC0 and VC1 in each stream_format, for TID 1.
//               stream_sb compares every line; irq_checker the err_wc_align and
//               resolution_mismatch flags of the frames.

class format_test extends ctrl_base_test;

  `uvm_component_utils(format_test)

  function new(string name, uvm_component parent);
    super.new(name, parent);
    ppi_only = 1'b0;
  endfunction

  virtual task test_body();
    csi2_pkt q [$];
    wait (rst_checked);
    bring_up('0, 1'b1);
    for (int s16 = 0; s16 < 2; s16++)
      for (int d16 = 0; d16 < 2; d16++) begin
        `uvm_info("FORMAT", $sformatf("stream_format %0d, dma_format %0d", s16, d16), UVM_LOW)
        formats(s16[0], d16[0]);
        wc_frame(CSI2_DT_RAW10, {80, 81, 82, 83, 84, 5, 4, 3, 2, 1});
        wc_frame(CSI2_DT_RAW12, {96, 97, 98, 3, 2, 1});
      end
    for (int s16 = 0; s16 < 2; s16++) begin
      `uvm_info("FORMAT", $sformatf("staggered HDR, stream_format %0d", s16), UVM_LOW)
      formats(s16[0], 1'b0);
      hdr_pkts(q, 1'b0);
      send_all(q);
    end
    // Ends the last capture.
    frame(frame_h);
  endtask

  // stream_format is changed with axis_enable at 0 (MAS 9.1 step 8), which sends the abort
  // beats of a fall of axis_enable; the DMA path is disabled.
  local task formats(bit s16, bit d16);
    env.ral.stream_config.axis_enable.set(0);
    wr(env.ral.stream_config, env.ral.stream_config.get());
    env.ral.stream_config.stream_format.set(s16);
    wr(env.ral.stream_config, env.ral.stream_config.get());
    #(3000.0);
    env.ral.stream_config.axis_enable.set(1);
    wr(env.ral.stream_config, env.ral.stream_config.get());
    env.ral.dma_control.dma_format.set(d16);
    wr(env.ral.dma_control, env.ral.dma_control.get());
  endtask

  // One frame on VC0 with one line of each Word Count.
  local task wc_frame(logic [5:0] dt, int unsigned wc [$]);
    fnum++;
    send(csi2_short_pkt(2'd0, CSI2_DT_FS, fnum));
    foreach (wc[i]) send(csi2_long_pkt(2'd0, dt, rand_bytes(wc[i])));
    send(csi2_short_pkt(2'd0, CSI2_DT_FE, fnum));
  endtask

endclass
