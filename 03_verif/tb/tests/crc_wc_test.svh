// File        : crc_wc_test.svh
// Description : Payload CRC and Word Count, in PHY or PPI mode on +LANES lanes, with the stream
//               and DMA paths disabled. After the bring-up:
//               - Null packets with Word Count 0 to 8 and correct CRC, and with bytes after the
//                 footer, raise nothing;
//               - Null packets with Word Count 1 to 8 and a wrong CRC: crc_error, and
//                 CRC_ERROR_COUNT advances once per packet;
//               - a line with a wrong CRC: crc_error, frame_level_err_vc0 at Frame End, capture
//                 dropped;
//               - a line with Word Count 0 carries no line: resolution_mismatch for a frame one
//                 line short, frame received;
//               - a line with bytes after its footer is received whole;
//               - bursts that end inside the packet: after the header, inside the payload, and in
//                 PPI mode after the first CRC byte and before it, on a Null packet and on a
//                 line: wc_corruption, no crc_error; in a frame, frame_level_err_vc0 and the
//                 capture dropped.
//               In PPI mode the bursts with a cut carry no trailing bytes, so that the cut is
//               seen; in PHY mode the cut is longer than the trailing bytes of the PHY.

class crc_wc_test extends ctrl_base_test;

  `uvm_component_utils(crc_wc_test)

  localparam logic [23:0] F_FLEVEL = 24'h00_0001;
  localparam logic [23:0] F_CRC    = 24'h00_0010;
  localparam logic [23:0] F_WC     = 24'h00_0100;
  localparam logic [23:0] F_DROP   = 24'h00_4000;
  localparam logic [23:0] F_RECV   = 24'h00_8000;
  localparam logic [23:0] F_RES    = 24'h10_0000;

  function new(string name, uvm_component parent);
    super.new(name, parent);
    ppi_only = 1'b0;
  endfunction

  virtual task test_body();
    uvm_reg_data_t c0;
    csi2_pkt       q [$];
    wait (rst_checked);
    bring_up('0, 1'b0);
    wr(env.ral.irq_status, 32'h00FF_FFFF);

    `uvm_info("CRC_WC", "correct packets", UVM_LOW)
    for (int n = 0; n <= 8; n++) send(null_pkt(n));
    for (int n = 1; n <= 7; n++) begin
      csi2_pkt p = null_pkt(4 + n);
      p.extra = rand_bytes(n);
      send(p);
    end
    flags('0, F_CRC | F_WC, "correct packets");

    `uvm_info("CRC_WC", "wrong CRC, Word Count 1 to 8", UVM_LOW)
    rd(env.ral.crc_error_count, c0);
    for (int n = 1; n <= 8; n++) begin
      csi2_pkt p = null_pkt(n);
      p.crc_xor = 16'($urandom_range(16'hFFFF, 1));
      send(p);
    end
    flags(F_CRC, F_WC | F_FLEVEL, "wrong CRC");
    expect_reg(env.ral.crc_error_count, 32'(c0 + 8), "after 8 CRC errors");

    `uvm_info("CRC_WC", "line with a wrong CRC", UVM_LOW)
    frame(frame_h, 1);
    frame(frame_h);
    flags(F_CRC | F_FLEVEL | F_DROP, F_WC, "line with a wrong CRC");

    `uvm_info("CRC_WC", "line with Word Count 0", UVM_LOW)
    frame_pkts(q, 2'd0);
    q[2] = csi2_long_pkt(2'd0, CSI2_DT_RAW10, rand_bytes(0));
    send_all(q);
    frame(frame_h);
    flags(F_RES | F_RECV, F_CRC | F_WC | F_DROP, "line with Word Count 0");

    `uvm_info("CRC_WC", "line with bytes after its footer", UVM_LOW)
    frame_pkts(q, 2'd0);
    q[1].extra = rand_bytes(3);
    q[3].extra = rand_bytes(6);
    send_all(q);
    frame(frame_h);
    flags(F_RECV, F_CRC | F_WC | F_RES | F_DROP, "line with bytes after its footer");

    `uvm_info("CRC_WC", "bursts ending inside the packet", UVM_LOW)
    if (!cfg.phy_mode) trailer(0);
    cut(cfg.phy_mode ? 200 : 16, -2, "after the header");
    cut(cfg.phy_mode ? 300 : 40, cfg.phy_mode ? 150 : 20, "in the payload");
    if (!cfg.phy_mode) begin
      cut(19, 1, "after the first CRC byte");
      cut(20, 2, "before the CRC");
    end
    frame_pkts(q, 2'd0);
    if (cfg.phy_mode) q[2] = line_pkt(2'd0, CSI2_DT_RAW10, 320);
    q[2].trunc = cfg.phy_mode ? 300 : 30;
    send_all(q);
    frame(frame_h);
    flags(F_WC | F_FLEVEL | F_DROP, F_CRC, "burst ending inside a line");
    trailer(-1);
    frame(frame_h);
    frame(frame_h);
    flags(F_RECV, F_CRC | F_WC, "frames after the errors");
  endtask

  // A Null packet of Word Count wc cut by n bytes, or after its header for n = -2.
  local task cut(int unsigned wc, int n, string what);
    csi2_pkt p = null_pkt(wc);
    p.trunc = (n == -2) ? wc + 2 : n;
    send(p);
    flags(F_WC, F_CRC, {"burst ending ", what});
  endtask

endclass
