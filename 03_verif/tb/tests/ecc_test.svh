// File        : ecc_test.svh
// Description : Packet header ECC, in PHY or PPI mode on +LANES lanes, with the stream and DMA
//               paths disabled. After the bring-up:
//               - a one-bit error at each of the 30 checked header positions of a generic short
//                 packet is corrected: ecc_1bit_error, the low half of ECC_ERROR_COUNT advances
//                 once per packet, and the entry read from GENERIC_SHORT_PACKET carries the sent
//                 header;
//               - errors in bits 7:6 of the ECC byte are not reported;
//               - a one-bit error at each position in the image lines of a few frames: the
//                 frames are received, PACKET_COUNT advances once per line;
//               - VC2 and VC3 packets with one-bit errors are counted, and their long packets
//                 advance PACKET_COUNT;
//               - two-bit errors: the short packet is not stored, a line drops its capture (in
//                 PPI mode also a line whose burst ends with its header), a Frame Start is lost
//                 so that the lines and the Frame End after it give frame_sync_err; frames are
//                 received again afterwards.
//               irq_checker compares every flag, counter step and ERROR_CAPTURE with the control
//               model, and reg_sb every register read.

class ecc_test extends ctrl_base_test;

  `uvm_component_utils(ecc_test)

  localparam logic [23:0] F_ECC1 = 24'h00_0020;
  localparam logic [23:0] F_ECC2 = 24'h00_0040;

  function new(string name, uvm_component parent);
    super.new(name, parent);
    ppi_only = 1'b0;
  endfunction

  virtual task test_body();
    uvm_reg_data_t c0, pc0;
    int unsigned   n_lines;
    wait (rst_checked);
    bring_up('0, 1'b0);
    wr(env.ral.irq_status, 32'h00FF_FFFF);

    `uvm_info("ECC", "one-bit errors in short packets", UVM_LOW)
    rd(env.ral.ecc_error_count, c0);
    for (int b = 0; b < 30; b++) begin
      csi2_pkt p = csi2_short_pkt(2'(b % 2), 6'(8 + b % 8), 16'($urandom()));
      p.hdr_flip = 32'd1 << b;
      send(p);
      if (b % 4 == 3) drain_gsp();
    end
    drain_gsp();
    flags(F_ECC1, F_ECC2, "one-bit errors in short packets");
    expect_reg(env.ral.ecc_error_count, {c0[31:16], 16'(c0[15:0] + 16'd30)},
               "after 30 one-bit errors");

    `uvm_info("ECC", "errors in bits 7:6 of the ECC byte", UVM_LOW)
    for (int k = 1; k <= 3; k++) begin
      csi2_pkt p = csi2_short_pkt(2'd0, 6'h08, 16'($urandom()));
      p.hdr_flip = 32'(k) << 30;
      send(p);
    end
    drain_gsp();
    flags('0, F_ECC1 | F_ECC2, "errors in bits 7:6 of the ECC byte");
    expect_reg(env.ral.ecc_error_count, {c0[31:16], 16'(c0[15:0] + 16'd30)},
               "after errors in bits 7:6");

    `uvm_info("ECC", "one-bit errors in image lines", UVM_LOW)
    rd(env.ral.packet_count, pc0);
    n_lines = 0;
    while (n_lines < 30) begin
      csi2_pkt q [$];
      frame_pkts(q, 2'd0);
      for (int unsigned y = 0; y < frame_h; y++) begin
        if (n_lines < 30) q[1 + y].hdr_flip = 32'd1 << n_lines;
        n_lines++;
      end
      send_all(q);
    end
    frame(frame_h);
    n_lines += frame_h;
    flags(F_ECC1 | 24'h00_8000, 24'h10_415F & ~F_ECC1, "one-bit errors in image lines");
    expect_reg(env.ral.packet_count, 32'(pc0 + n_lines), "after the frames");

    `uvm_info("ECC", "one-bit errors on VC2 and VC3", UVM_LOW)
    begin
      csi2_pkt p = csi2_short_pkt(2'd2, 6'h08, 16'($urandom()));
      csi2_pkt l = line_pkt(2'd3);
      p.hdr_flip = 32'd1 << $urandom_range(29);
      l.hdr_flip = 32'd1 << $urandom_range(29);
      rd(env.ral.packet_count, pc0);
      send(p);
      send(l);
      flags(F_ECC1, F_ECC2 | 24'h00_008A, "one-bit errors on VC2 and VC3");
      expect_reg(env.ral.packet_count, 32'(pc0 + 1), "after a long packet on VC3");
      drain_gsp();
    end

    `uvm_info("ECC", "two-bit errors in short packets", UVM_LOW)
    for (int k = 0; k < 6; k++) begin
      csi2_pkt p = csi2_short_pkt(2'd0, 6'h0B, 16'($urandom()));
      int      a = $urandom_range(29);
      int      b = (a + 1 + $urandom_range(28)) % 30;
      p.hdr_flip = (32'd1 << a) | (32'd1 << b);
      send(p);
    end
    drain_gsp();
    flags(F_ECC2, F_ECC1, "two-bit errors in short packets");

    `uvm_info("ECC", "two-bit error in a line", UVM_LOW)
    begin
      csi2_pkt q [$];
      frame_pkts(q, 2'd0);
      q[2].hdr_flip = 32'h0000_0003;
      send_all(q);
      frame(frame_h);
      flags(F_ECC2 | 24'h00_4000, F_ECC1 | 24'h00_0001, "two-bit error in a line");
    end

    // The burst ends with the header word, before the header is resolved.
    if (!cfg.phy_mode) begin
      csi2_pkt q [$];
      `uvm_info("ECC", "two-bit error in a line cut after its header", UVM_LOW)
      frame_pkts(q, 2'd0);
      q[2].hdr_flip = 32'h0000_0003;
      q[2].trunc    = q[2].get_bytes().size() - 4;
      trailer(0);
      send_all(q);
      trailer(-1);
      frame(frame_h);
      flags(F_ECC2 | 24'h00_4000, F_ECC1 | 24'h00_0001, "two-bit error in a line cut short");
    end

    `uvm_info("ECC", "two-bit error in a Frame Start", UVM_LOW)
    begin
      csi2_pkt q [$];
      frame_pkts(q, 2'd0);
      q[0].hdr_flip = 32'h0081_0000;
      send_all(q);
      flags(F_ECC2 | 24'h00_0002, F_ECC1, "two-bit error in a Frame Start");
    end

    `uvm_info("ECC", "frames after the errors", UVM_LOW)
    frame(frame_h);
    frame(frame_h);
    frame(frame_h);
    flags(24'h00_8000, F_ECC1 | F_ECC2 | 24'h00_0003, "frames after the errors");
  endtask

endclass
