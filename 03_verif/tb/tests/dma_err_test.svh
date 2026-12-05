// File        : dma_err_test.svh
// Description : Abort cases of the DMA path (MAS 9.3), in PPI mode on +LANES lanes,
//               RAW10 frames of 64 x 4 on VC0, metadata capture enabled, stream path disabled.
//               Each case runs with err_frame_policy 1, then 0; the DMA model predicts the
//               aborted buffer, released as SW_OWNED_ERROR with buf_done_err for policy 1 and
//               returned to free without notice for 0, and mem_sb checks the lines up to
//               bufN_last_valid_line:
//               - a line longer than bytes_per_line, a line past the RAW region, embedded
//                 payload past the metadata area and a record longer than the metadata area:
//                 buffer_overflow and BUFFER_STATUS.dma_overflow;
//               - DMA_CONTROL.dma_abort set during a frame, and frames while it stays set (no
//                 claim, no drop); dma_abort set while an embedded line is written;
//               - dma_enable cleared during a frame;
//               - a capture dropped by Control FSM: uncorrectable header, CRC error and a packet
//                 cut short (Word Count) during a frame;
//               - core_enable cleared during a frame.
//               Input errors that drop no capture, while the DMA writes:
//               - Frame End lost: the capture ends at the next Frame Start and its buffer is
//                 valid;
//               - Frame Start lost: its frame is not written, the capture before it ends at the
//                 next Frame Start and is valid;
//               - a line lost with no drop cause (its header on VC2): the buffer is valid with
//                 one line less, and the record has height_mismatch.
//               Each case reports the buffers the model aborted and released valid since its
//               start; for the cases with a known outcome they are checked.
//               The write error responses are injected by axi_err_test.

class dma_err_test extends dma_base_test;

  `uvm_component_utils(dma_err_test)

  local int unsigned n0_abort, n0_error, n0_valid;

  function new(string name, uvm_component parent);
    super.new(name, parent);
    meta_en   = 1'b1;
    axis_on   = 1'b0;
    slow_loss = 1'b0;
  endfunction

  virtual task test_body();
    wait (rst_checked);
    bring_up_dma();
    for (int p = 1; p >= 0; p--) begin
      policy = p[0];
      `uvm_info("DMA_ERR", $sformatf("err_frame_policy %0d", policy), UVM_LOW)
      bpl = frame_w * 5 / 4 - 8;
      reconfigure();
      mark();
      frame(frame_h);
      case_end("line longer than bytes_per_line");
      bpl      = 0;
      buf_size = 32'(2 * 80);
      reconfigure();
      mark();
      frame(frame_h);
      case_end("line past the RAW region");
      buf_size  = 32'h0001_0000;
      meta_size = 32'h0000_0080;
      reconfigure();
      mark();
      emb_frame(frame_h, 1, 32);
      case_end("embedded payload past the metadata area");
      meta_size = 32'h0000_0010;
      reconfigure();
      mark();
      frame(frame_h);
      case_end("record past the metadata area");
      meta_size = 32'h0000_0200;
      reconfigure();
      dma_abort_case();
      abort_emb_case();
      enable_case();
      drop_case("uncorrectable header", 0);
      drop_case("CRC error", 1);
      drop_case("packet cut short", 2);
      core_case();
      fe_lost_case();
      fs_lost_case();
      line_lost_case();
    end
    finish();
  endtask

  local function void mark();
    n0_abort = env.dma.n_aborted;
    n0_error = env.dma.n_error;
    n0_valid = env.dma.n_valid;
  endfunction

  // The next frame ends the capture of the case; the buffers are served and drained, and the
  // counts since mark() are reported, and checked when exp_abort or exp_valid is not negative.
  local task case_end(string what, int exp_abort = -1, int exp_valid = -1);
    int unsigned n_abort, n_valid;
    frame(frame_h);
    settle();
    #(env.dma.drain_ns + 1000.0);
    n_abort = env.dma.n_aborted - n0_abort;
    n_valid = env.dma.n_valid - n0_valid;
    `uvm_info("DMA_ERR", $sformatf("%s: %0d aborted, %0d released in error, %0d valid", what,
                                   n_abort, env.dma.n_error - n0_error, n_valid), UVM_LOW)
    if (exp_abort >= 0 && n_abort != exp_abort)
      fail($sformatf("%s: %0d buffers aborted, expected %0d", what, n_abort, exp_abort));
    if (exp_valid >= 0 && n_valid != exp_valid)
      fail($sformatf("%s: %0d buffers valid, expected %0d", what, n_valid, exp_valid));
    wr(env.ral.irq_status, 32'h00FF_FFFF);
  endtask

  local task dma_abort_case();
    mark();
    frame(frame_h);
    frame_head(2);
    env.ral.dma_control.dma_abort.set(1);
    wr(env.ral.dma_control, env.ral.dma_control.get());
    frame_tail(frame_h - 2);
    repeat (2) frame(frame_h);
    env.ral.dma_control.dma_abort.set(0);
    wr(env.ral.dma_control, env.ral.dma_control.get());
    settle();
    #(env.dma.drain_ns + 1000.0);
    case_end("dma_abort");
  endtask

  // dma_abort set while an embedded line of 256 bytes is written to the metadata area.
  local task abort_emb_case();
    csi2_pkt q [$];
    mark();
    frame(frame_h);
    frame_pkts(q, 2'd0, frame_h);
    q.insert(1, csi2_long_pkt(2'd0, meta_dt, rand_bytes(256)));
    send(q.pop_front());
    fork
      send(q.pop_front());
      begin
        #(800.0);
        env.ral.dma_control.dma_abort.set(1);
        wr(env.ral.dma_control, env.ral.dma_control.get());
      end
    join
    send_all(q);
    env.ral.dma_control.dma_abort.set(0);
    wr(env.ral.dma_control, env.ral.dma_control.get());
    settle();
    #(env.dma.drain_ns + 1000.0);
    case_end("dma_abort during an embedded line");
  endtask

  local task enable_case();
    mark();
    frame(frame_h);
    frame_head(2);
    env.ral.dma_control.dma_enable.set(0);
    wr(env.ral.dma_control, env.ral.dma_control.get());
    frame_tail(frame_h - 2);
    settle();
    #(env.dma.drain_ns + 1000.0);
    svc.dma_restart();
    case_end("dma_enable cleared");
  endtask

  // Line 2 of a frame dropped by Control FSM: 0 header with two bits inverted, 1 CRC error,
  // 2 burst ending inside the payload. The capture of the frame before it ends at its Frame
  // Start and is valid; the open capture of the previous case too.
  local task drop_case(string what, int unsigned kind);
    csi2_pkt p;
    mark();
    frame(frame_h);
    frame_head(2);
    p = line_pkt(2'd0);
    case (kind)
      0:       p.hdr_flip = 32'h0000_0003;
      1:       p.crc_xor  = 16'h8000;
      default: p.trunc    = 30;
    endcase
    // No trailing byte, so that the bytes cut cannot be made up by them.
    if (kind == 2) trailer(0);
    send(p);
    trailer(-1);
    frame_tail(frame_h - 3);
    case_end({"capture dropped by Control FSM, ", what}, 1, 2);
  endtask

  local task core_case();
    mark();
    frame(frame_h);
    frame_head(2);
    core_enable(1'b0);
    #(2000.0);
    core_enable(1'b1);
    frame_tail(frame_h - 2);
    case_end("core_enable cleared", 1, 2);
  endtask

  local task fe_lost_case();
    mark();
    frame(frame_h);
    frame_head(frame_h);
    case_end("Frame End lost", 0, 3);
  endtask

  local task fs_lost_case();
    mark();
    frame(frame_h);
    fnum++;
    frame_tail(frame_h);
    case_end("Frame Start lost", 0, 2);
  endtask

  local task line_lost_case();
    mark();
    frame(frame_h);
    frame_head(2);
    send(line_pkt(2'd2));
    frame_tail(frame_h - 3);
    flags(24'h10_0000, 24'h00_4000, "line on VC2 inside a frame");
    case_end("line on VC2 inside a frame", 0, 3);
  endtask

endclass
