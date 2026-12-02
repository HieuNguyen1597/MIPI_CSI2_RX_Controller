// File        : clock_test.svh
// Description : Clock domains and the asynchronous FIFO between Lane Management and Packet
//               Analyzer, in PPI mode on +LANES lanes, for the clock profile of +CLK_PROFILE and
//               the line rate of +RATE, with the stream and DMA paths disabled. After the
//               bring-up:
//               - frames, header and CRC errors, SoT errors and short packets, as in the other
//                 tests, with every status read compared by reg_sb;
//               - long packets back to back: none is lost or damaged in the FIFO (no ECC, CRC or
//                 Word Count error, PACKET_COUNT advances once per packet);
//               - core_enable = 0: the FIFO is held flushed, the packets sent meanwhile are not
//                 read and not counted;
//               - core_enable cleared and set again during a burst, and soft_reset during a
//                 burst: the rest of the burst is ignored with no error, the packets after it are
//                 read.
//               With MIN, sys_clk and rxbyteclkhs both run at 224 MHz (+RATE=1792).

class clock_test extends ctrl_base_test;

  `uvm_component_utils(clock_test)

  localparam logic [23:0] F_PKT_ERR = 24'h00_0170;   // wc, ecc 2-bit, ecc 1-bit, crc
  localparam logic [23:0] F_RECV    = 24'h00_8000;

  function new(string name, uvm_component parent);
    super.new(name, parent);
  endfunction

  virtual task test_body();
    uvm_reg_data_t pc0;
    wait (rst_checked);
    `uvm_info("CLOCK", cfg.clk.convert2string(), UVM_LOW)
    bring_up('0, 1'b0);
    wr(env.ral.irq_status, 32'h00FF_FFFF);

    `uvm_info("CLOCK", "frames and errors", UVM_LOW)
    begin
      csi2_pkt p = csi2_short_pkt(2'd1, 6'h0D, 16'h3C3C);
      p.hdr_flip = 32'h0000_1000;
      frame(frame_h);
      frame(frame_h, 2);
      send(p);
      send(csi2_short_pkt(2'd0, 6'h09, 16'h0001), 4'(1 << (lanes - 1)));
      frame(frame_h);
      frame(frame_h);
      flags(F_RECV | 24'h00_0230, 24'h00_0140, "frames and errors");
      drain_gsp();
    end

    `uvm_info("CLOCK", "long packets back to back", UVM_LOW)
    rd(env.ral.packet_count, pc0);
    for (int k = 0; k < 16; k++) send(null_pkt(2048 + 4 * k + k % 4), '0, '0, '0, '0, 300.0);
    flags('0, F_PKT_ERR, "long packets back to back");
    expect_reg(env.ral.packet_count, 32'(pc0 + 16), "after 16 long packets");

    `uvm_info("CLOCK", "core_enable = 0", UVM_LOW)
    core_enable(1'b0);
    #(1000.0);
    rd(env.ral.packet_count, pc0);
    for (int k = 0; k < 4; k++) send(null_pkt(256));
    send(csi2_short_pkt(2'd0, 6'h08, 16'h1111));
    #(2000.0);
    expect_reg(env.ral.packet_count, pc0[31:0], "with core_enable = 0");
    expect_reg(env.ral.generic_short_packet, 32'h0, "with core_enable = 0");
    core_enable(1'b1);
    frame(frame_h);
    frame(frame_h);
    flags(24'h00_4000 | F_RECV, F_PKT_ERR, "frames after core_enable = 0");

    `uvm_info("CLOCK", "core_enable cleared and set during a burst", UVM_LOW)
    cut_burst(1'b0);
    `uvm_info("CLOCK", "soft_reset during a burst", UVM_LOW)
    cut_burst(1'b1);
  endtask

  // A long burst with a correct CRC, cut by core_enable = 0 or soft_reset from 1 us after its
  // start for 0.5 us, then packets read as usual.
  local task cut_burst(bit sr);
    uvm_reg_data_t pc0;
    fork
      send(null_pkt(1024 * lanes));
      begin
        #(1000.0);
        if (sr) soft_reset(1'b1);
        else core_enable(1'b0);
        #(500.0);
        if (sr) soft_reset(1'b0);
        else core_enable(1'b1);
      end
    join
    #(2000.0);
    flags('0, F_PKT_ERR, sr ? "burst cut by soft_reset" : "burst cut by core_enable");
    if (sr) wr(env.ral.irq_status, 32'h00FF_FFFF);
    rd(env.ral.packet_count, pc0);
    for (int k = 0; k < 4; k++) send(null_pkt(100 + k));
    send(csi2_short_pkt(2'd0, 6'h08, 16'h2222));
    flags('0, F_PKT_ERR, "packets after the cut burst");
    expect_reg(env.ral.packet_count, 32'(pc0 + 4), "after the cut burst");
    drain_gsp();
    frame(frame_h);
    frame(frame_h);
    frame(frame_h);
    flags(F_RECV, F_PKT_ERR, "frames after the cut burst");
  endtask

endclass
