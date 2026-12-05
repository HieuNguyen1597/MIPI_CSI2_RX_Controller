// File        : lane_test.svh
// Description : Byte order across the lanes and the merge into 32-bit words, in PHY or PPI mode
//               on +LANES lanes, with the stream path enabled and the DMA path disabled. RAW10
//               frames of 64, 68, 72 and 76 pixels per line (Word Count 80, 85, 90 and 95) and
//               RAW12 frames of 64, 66, 68 and 70 pixels (96, 99, 102 and 105), so that each
//               Word Count modulo 4 ends a packet on each byte of the last word, and on each lane
//               when the packet is split over the lanes. Then a staggered HDR capture with lines
//               of 76 pixels. In PPI mode on two lanes or more, frames whose bursts end on lane
//               1, then on lane 0, three byte clocks after the other lanes. stream_sb compares
//               every line; irq_checker the resolution flags.

class lane_test extends ctrl_base_test;

  `uvm_component_utils(lane_test)

  function new(string name, uvm_component parent);
    super.new(name, parent);
    ppi_only = 1'b0;
  endfunction

  virtual task test_body();
    csi2_pkt q [$];
    int unsigned w10 [$] = {64, 68, 72, 76};
    int unsigned w12 [$] = {64, 66, 68, 70};
    wait (rst_checked);
    bring_up('0, 1'b1);
    foreach (w10[i]) begin
      `uvm_info("LANE", $sformatf("RAW10, %0d pixels per line", w10[i]), UVM_LOW)
      frame_of(CSI2_DT_RAW10, w10[i]);
    end
    foreach (w12[i]) begin
      `uvm_info("LANE", $sformatf("RAW12, %0d pixels per line", w12[i]), UVM_LOW)
      frame_of(CSI2_DT_RAW12, w12[i]);
    end
    `uvm_info("LANE", "staggered HDR", UVM_LOW)
    frame_w = 76;
    hdr_pkts(q, 1'b0);
    send_all(q);
    frame(frame_h);
    if (!cfg.phy_mode && lanes > 1)
      for (int x = 0; x < 2; x++) begin
        `uvm_info("LANE", $sformatf("lane %0d ending 3 byte clocks after the others", x),
                  UVM_LOW)
        cfg.tx.trail_extra[x] = 3;
        frame_of(CSI2_DT_RAW10, 76);
        cfg.tx.trail_extra[x] = 0;
      end
  endtask

  local task frame_of(logic [5:0] dt, int unsigned w);
    fnum++;
    send(csi2_short_pkt(2'd0, CSI2_DT_FS, fnum));
    repeat (frame_h) send(line_pkt(2'd0, dt, w));
    send(csi2_short_pkt(2'd0, CSI2_DT_FE, fnum));
  endtask

endclass
