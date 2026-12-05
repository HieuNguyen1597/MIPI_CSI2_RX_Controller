// File        : dt_vc_test.svh
// Description : Data Type routing and Virtual Channels, in PHY or PPI mode on +LANES lanes, with
//               the stream and DMA paths disabled. After the bring-up (metadata_dt 0x12, capture
//               off):
//               - a frame with RAW10 and RAW12 lines, Null, Blanking, the metadata Data Type,
//                 unsupported long Data Types, Line Start, Line End and the reserved short codes
//                 0x04 to 0x07: unsupported_dt, null_blank_seen, the frame received with no
//                 resolution_mismatch, nothing stored in the short packet FIFO;
//               - long packets outside a frame: only image and embedded lines give
//                 frame_sync_err; soft_reset clears null_blank_seen;
//               - metadata capture on: embedded lines before and after the first image line,
//                 embedded line outside a frame; a staggered HDR capture whose VC1 frame has a
//                 Line Start, an embedded line and a Line End before its image lines;
//               - metadata_dt at 0x10 and 0x2B with capture on: dt_conflict, Null packets and
//                 RAW10 lines taken as embedded data; dt_conflict stays set until soft_reset;
//               - VC2 and VC3: Frame Start, Frame End, Line Start, Line End, RAW10 and RAW12
//                 lines, embedded lines, a short packet of code 0x08, a CRC error, a cut burst,
//                 an unsupported Data Type and a Null packet raise nothing but
//                 vc_unsupported_seen; the short packets are not stored.

class dt_vc_test extends ctrl_base_test;

  `uvm_component_utils(dt_vc_test)

  localparam logic [23:0] F_SYNC0  = 24'h00_0002;
  localparam logic [23:0] F_UNSUP  = 24'h00_0080;
  localparam logic [23:0] F_RECV   = 24'h00_8000;
  localparam logic [23:0] F_RES    = 24'h10_0000;
  localparam logic [31:0] ST_MASK  = 32'h0000_1090;   // vc_unsupported, dt_conflict, null_blank
  localparam logic [31:0] ST_NULL  = 32'h0000_0010;
  localparam logic [31:0] ST_CONF  = 32'h0000_0080;
  localparam logic [31:0] ST_VC    = 32'h0000_1000;

  // Long Data Types of no path: generic 8-bit, YUV, RGB, RAW8, RAW14, user defined.
  localparam logic [5:0] UNSUP [9] = '{6'h13, 6'h17, 6'h1E, 6'h22, 6'h24, 6'h2A, 6'h2D, 6'h30,
                                       6'h37};

  function new(string name, uvm_component parent);
    super.new(name, parent);
    ppi_only = 1'b0;
  endfunction

  virtual task test_body();
    csi2_pkt q [$];
    wait (rst_checked);
    bring_up('0, 1'b0);
    wr(env.ral.irq_status, 32'h00FF_FFFF);
    expect_reg(env.ral.core_status, 32'h0, "after the bring-up", ST_MASK);

    `uvm_info("DT_VC", "Data Types inside a frame", UVM_LOW)
    q = {};
    q.push_back(csi2_short_pkt(2'd0, CSI2_DT_FS, ++fnum));
    q.push_back(null_pkt(12));
    q.push_back(csi2_long_pkt(2'd0, 6'h11, rand_bytes(20)));
    q.push_back(csi2_long_pkt(2'd0, 6'h12, rand_bytes(16)));
    q.push_back(line_pkt(2'd0));
    for (int c = 2; c <= 7; c++) q.push_back(csi2_short_pkt(2'd0, 6'(c), 16'($urandom())));
    q.push_back(line_pkt(2'd0, CSI2_DT_RAW12));
    foreach (UNSUP[i]) q.push_back(csi2_long_pkt(2'd0, UNSUP[i], rand_bytes(8 + i)));
    q.push_back(line_pkt(2'd0));
    q.push_back(line_pkt(2'd0, CSI2_DT_RAW12));
    q.push_back(csi2_short_pkt(2'd0, CSI2_DT_FE, fnum));
    send_all(q);
    frame(frame_h);
    flags(F_UNSUP | F_RECV, F_RES | 24'h00_000F, "Data Types inside a frame");
    expect_reg(env.ral.core_status, ST_NULL, "after Null and Blanking packets", ST_MASK);
    drain_gsp();

    `uvm_info("DT_VC", "long packets outside a frame", UVM_LOW)
    send(null_pkt(8));
    send(csi2_long_pkt(2'd0, 6'h24, rand_bytes(12)));
    send(csi2_long_pkt(2'd0, 6'h12, rand_bytes(12)));
    flags(F_UNSUP, F_SYNC0, "Null, unsupported and metadata packets outside a frame");
    send(line_pkt(2'd0));
    send(line_pkt(2'd0, CSI2_DT_RAW12));
    flags(F_SYNC0, F_UNSUP, "image lines outside a frame");
    soft_reset_pulse();
    expect_reg(env.ral.core_status, 32'h0, "after soft_reset", ST_MASK);

    `uvm_info("DT_VC", "metadata capture on", UVM_LOW)
    metadata(6'h12, 1'b1);
    q = {};
    q.push_back(csi2_short_pkt(2'd0, CSI2_DT_FS, ++fnum));
    q.push_back(csi2_long_pkt(2'd0, 6'h12, rand_bytes(16)));
    repeat (frame_h - 1) q.push_back(line_pkt(2'd0));
    q.push_back(csi2_long_pkt(2'd0, 6'h12, rand_bytes(8)));
    q.push_back(line_pkt(2'd0));
    q.push_back(csi2_short_pkt(2'd0, CSI2_DT_FE, fnum));
    send_all(q);
    frame(frame_h);
    flags(F_RECV, F_UNSUP | F_RES | 24'h00_000F, "embedded lines in a frame");
    send(csi2_long_pkt(2'd0, 6'h12, rand_bytes(8)));
    flags(F_SYNC0, F_UNSUP, "embedded line outside a frame");
    begin
      int unsigned k = 0;
      hdr_pkts(q, 1'b0);
      while (q[k].vc != 2'd1) k++;
      q.insert(k + 1, csi2_short_pkt(2'd1, 6'h03, 16'd0));
      q.insert(k + 1, csi2_long_pkt(2'd1, 6'h12, rand_bytes(16)));
      q.insert(k + 1, csi2_short_pkt(2'd1, 6'h02, 16'd0));
      send_all(q);
    end
    flags(F_RECV, F_UNSUP | F_RES | 24'h00_000F, "Line Start, embedded line, Line End on VC1");
    expect_reg(env.ral.core_status, 32'h0, "with metadata capture on", ST_MASK);

    `uvm_info("DT_VC", "metadata_dt 0x10 with capture on", UVM_LOW)
    metadata(6'h10, 1'b1);
    expect_reg(env.ral.core_status, ST_CONF, "with metadata_dt 0x10", ST_MASK);
    send(null_pkt(8));
    flags(F_SYNC0, F_UNSUP, "Null packet taken as embedded data");

    `uvm_info("DT_VC", "metadata_dt 0x2B with capture on", UVM_LOW)
    metadata(6'h2B, 1'b1);
    frame_pkts(q, 2'd0, 2);
    send_all(q);
    frame_pkts(q, 2'd0, 2);
    send_all(q);
    flags(F_RES | F_RECV, F_UNSUP | F_SYNC0, "RAW10 lines taken as embedded data");
    metadata(6'h12, 1'b0);
    expect_reg(env.ral.core_status, ST_CONF, "after metadata_dt 0x12 again", ST_MASK);
    soft_reset_pulse();
    expect_reg(env.ral.core_status, 32'h0, "after soft_reset", ST_MASK);

    `uvm_info("DT_VC", "VC2 and VC3", UVM_LOW)
    begin
      csi2_pkt c = line_pkt(2'd3);
      csi2_pkt t = line_pkt(2'd2);
      c.crc_xor = 16'h0100;
      t.trunc   = 30;
      for (int v = 2; v <= 3; v++) begin
        send(csi2_short_pkt(2'(v), CSI2_DT_FS, 16'd1));
        send(csi2_short_pkt(2'(v), 6'h02, 16'd0));
        send(line_pkt(2'(v)));
        send(line_pkt(2'(v), CSI2_DT_RAW12));
        send(csi2_long_pkt(2'(v), 6'h12, rand_bytes(12)));
        send(csi2_short_pkt(2'(v), 6'h03, 16'd0));
        send(csi2_short_pkt(2'(v), CSI2_DT_FE, 16'd1));
        send(csi2_short_pkt(2'(v), 6'h08, 16'($urandom())));
      end
      send(c);
      send(t);
      send(csi2_long_pkt(2'd3, 6'h24, rand_bytes(12)));
      send(csi2_long_pkt(2'd2, 6'h10, rand_bytes(12)));
      flags('0, 24'h00_01FF, "packets on VC2 and VC3");
      expect_reg(env.ral.core_status, ST_VC, "after packets on VC2 and VC3", ST_MASK);
      drain_gsp();
    end

    `uvm_info("DT_VC", "frames after the checks", UVM_LOW)
    frame(frame_h);
    frame(frame_h);
    flags(F_RECV, F_UNSUP | F_RES | 24'h00_000F, "frames after the checks");
  endtask

  local task metadata(logic [5:0] dt, bit en);
    env.ral.metadata_dt_config.metadata_dt.set(dt);
    env.ral.metadata_dt_config.metadata_capture_en.set(en);
    wr(env.ral.metadata_dt_config, env.ral.metadata_dt_config.get());
    #(1000.0);
  endtask

endclass
