// File        : drop_test.svh
// Description : Frame drops of Control FSM for the causes of the packet path and core_enable, in
//               PPI mode on +LANES lanes, with the stream and DMA paths disabled. After the
//               bring-up:
//               - each packet cause in a line of a linear capture: two-bit header error, burst
//                 discarded by Lane Management, CRC error, burst cut inside the line; the capture
//                 is dropped (frame_dropped, FRAME_DROP_COUNT), the next lead Frame Start opens a
//                 capture that is received;
//               - a second cause in the same frame, and a CRC error on the dropped channel, do
//                 not drop another capture;
//               - a cause with no capture open, after a staggered HDR capture has ended, and one
//                 while waiting for a lead Frame Start: nothing is dropped;
//               - staggered HDR: a cause in a lead line before the lag Frame Start, and one in a
//                 lag line; the lag frame still joins the dropped capture, and the next captures
//                 pair as before;
//               - core_enable cleared between two lines of a capture, and during a burst: the
//                 capture is dropped, the packet cut by the flush is not read;
//               - core_enable cleared after a staggered HDR capture has ended, with no capture
//                 open: nothing is dropped, and the next captures are received.
//               Each case checks the counts of FRAME_COUNT and FRAME_DROP_COUNT; irq_checker
//               checks every event and ERROR_CAPTURE against the control model.

class drop_test extends ctrl_base_test;

  `uvm_component_utils(drop_test)

  localparam logic [23:0] F_DROP = 24'h00_4000;
  localparam logic [23:0] F_RECV = 24'h00_8000;

  typedef enum int unsigned {C_ECC2, C_ABORT, C_CRC, C_CUT} cause_e;

  function new(string name, uvm_component parent);
    super.new(name, parent);
  endfunction

  virtual task test_body();
    csi2_pkt q [$];
    wait (rst_checked);
    bring_up('0, 1'b0);
    frame(frame_h);
    wr(env.ral.irq_status, 32'h00FF_FFFF);

    // Before each frame X the capture of the previous frame is open; X's Frame Start ends it,
    // X is dropped at its line 1 and ends at Y's Frame Start, Y ends at Z's.
    for (int c = 0; c <= int'(C_CUT); c++) begin
      cause_e k = cause_e'(c);
      `uvm_info("DROP", {"cause in a line: ", k.name()}, UVM_LOW)
      counts(3, 1, {"cause in a line: ", k.name()}, k, 1, 1'b0);
    end

    `uvm_info("DROP", "two causes in one frame", UVM_LOW)
    counts(3, 1, "two causes in one frame", C_CRC, 1, 1'b1);

    `uvm_info("DROP", "cause with no capture open", UVM_LOW)
    begin
      uvm_reg_data_t f0, d0;
      read_counts(f0, d0);
      hdr_pkts(q, 1'b0);
      send_all(q);
      send(bad_null());
      hdr_pkts(q, 1'b0);
      send_all(q);
      flags(F_RECV, F_DROP, "cause after an HDR capture");
      // the open linear capture, then the two HDR captures
      expect_counts(f0, d0, 3, 0, "cause after an HDR capture");
    end

    `uvm_info("DROP", "staggered HDR: cause before the lag Frame Start", UVM_LOW)
    hdr_drop(1, "cause in the first lead line");
    `uvm_info("DROP", "staggered HDR: cause in a lag line", UVM_LOW)
    hdr_drop(4, "cause in a lag line");

    `uvm_info("DROP", "core_enable cleared between two lines", UVM_LOW)
    begin
      uvm_reg_data_t f0, d0;
      frame(frame_h);
      read_counts(f0, d0);
      frame_pkts(q, 2'd0);
      for (int i = 0; i < 3; i++) send(q[i]);
      core_enable(1'b0);
      #(2000.0);
      core_enable(1'b1);
      send(bad_null());
      flags(F_DROP, '0, "core_enable cleared in a capture");
      expect_counts(f0, d0, 2, 1, "core_enable cleared in a capture");
      frame(frame_h);
      frame(frame_h);
      flags(F_RECV, F_DROP, "frames after core_enable = 0");
    end

    `uvm_info("DROP", "core_enable cleared during a burst", UVM_LOW)
    begin
      uvm_reg_data_t f0, d0;
      csi2_pkt       p = null_pkt(512 * lanes);
      read_counts(f0, d0);
      p.crc_xor = 16'h0001;
      fork
        send(p);
        begin
          #(1000.0);
          core_enable(1'b0);
          #(500.0);
          core_enable(1'b1);
        end
      join
      flags(F_DROP, 24'h00_0110, "core_enable cleared during a burst");
      expect_counts(f0, d0, 1, 1, "core_enable cleared during a burst");
      frame(frame_h);
      frame(frame_h);
      flags(F_RECV, F_DROP, "frames after core_enable = 0 in a burst");
    end

    `uvm_info("DROP", "core_enable cleared with no capture open", UVM_LOW)
    begin
      uvm_reg_data_t f0, d0;
      frame(frame_h);
      hdr_pkts(q, 1'b0);
      send_all(q);
      #(3000.0);
      read_counts(f0, d0);
      core_enable(1'b0);
      #(2000.0);
      core_enable(1'b1);
      hdr_pkts(q, 1'b0);
      send_all(q);
      flags(F_RECV, F_DROP, "core_enable cleared with no capture open");
      expect_counts(f0, d0, 1, 0, "core_enable cleared with no capture open");
    end
  endtask

  // Frames X, Y and Z, the cause in line 'line' of X; with second set, X also has a CRC error in
  // its last line and the cause of 'second' after it. n_f captures end, n_d of them dropped.
  local task counts(int unsigned n_f, int unsigned n_d, string what, cause_e k, int line,
                    bit second);
    uvm_reg_data_t f0, d0;
    csi2_pkt       q [$];
    read_counts(f0, d0);
    frame_pkts(q, 2'd0);
    foreach (q[i]) begin
      if (i == line + 1) send_cause(q[i], k);
      else if (second && i == frame_h) send_cause(q[i], C_ABORT);
      else if (second && i == frame_h - 1) send_cause(q[i], C_CRC);
      else send(q[i]);
    end
    frame(frame_h);
    frame(frame_h);
    flags(F_DROP | F_RECV, '0, what);
    expect_counts(f0, d0, n_f, n_d, what);
  endtask

  // Packet p with the cause k.
  local task send_cause(csi2_pkt p, cause_e k);
    case (k)
      C_ECC2:  p.hdr_flip = 32'h0000_0300;
      C_CRC:   p.crc_xor  = 16'h0400;
      C_CUT: begin
        trailer(0);
        p.trunc = 20;
      end
      default: ;
    endcase
    send(p, '0, (k == C_ABORT) ? 4'b0001 : 4'b0000);
    trailer(-1);
  endtask

  // HDR capture with the cause in packet idx of the interleaved list, then two HDR captures.
  local task hdr_drop(int idx, string what);
    uvm_reg_data_t f0, d0;
    csi2_pkt       q [$];
    hdr_pkts(q, 1'b0);
    send(q[0]);
    read_counts(f0, d0);
    for (int i = 1; i < q.size(); i++) begin
      if (i == idx) send_cause(q[i], C_CRC);
      else send(q[i]);
    end
    repeat (2) begin
      hdr_pkts(q, 1'b0);
      send_all(q);
    end
    flags(F_DROP | F_RECV, 24'h00_000A, what);
    expect_counts(f0, d0, 3, 1, what);
  endtask

  local function csi2_pkt bad_null();
    csi2_pkt p = null_pkt(8);
    p.crc_xor = 16'h0010;
    return p;
  endfunction

  local task read_counts(output uvm_reg_data_t f, output uvm_reg_data_t d);
    rd(env.ral.frame_count, f);
    rd(env.ral.frame_drop_count, d);
  endtask

  local task expect_counts(uvm_reg_data_t f0, uvm_reg_data_t d0, int unsigned n_f,
                           int unsigned n_d, string what);
    expect_reg(env.ral.frame_count, 32'(f0 + n_f), {what, ": FRAME_COUNT"});
    expect_reg(env.ral.frame_drop_count, 32'(d0 + n_d), {what, ": FRAME_DROP_COUNT"});
  endtask

endclass
