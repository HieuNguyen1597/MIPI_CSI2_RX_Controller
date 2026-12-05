// File        : sot_err_test.svh
// Description : Start-of-Transmission error status, in PPI mode on +LANES lanes. After the
//               bring-up:
//               - errsoths on each lane in turn: LANE_STATUS laneX_sot_error is set and stays set;
//                 errsoths held for a whole burst on the last lane: the packet is still received;
//               - errsotsynchs on the last lane: laneX_sot_sync_error, and LANE_ALIGN_STATUS gives
//                 abort_sync_err with abort_lane_sync_seen 0 for that lane only; the same when
//                 that lane still gives its bytes, which are not taken;
//               - errsotsynchs on every lane, and errsoths with errsotsynchs in one burst;
//               - errsotsynchs in a line of a frame: frame_level_err_vc0 at Frame End, the
//                 capture dropped, ERROR_CAPTURE with no channel;
//               - with the clock lane in Stop State and rxbyteclkhs stopped, both registers keep
//                 their values; active_lanes written then is applied only once rxbyteclkhs runs
//                 again (two lanes only);
//               - soft_reset clears the SoT flags of LANE_STATUS with rxbyteclkhs stopped, and the
//                 abort cause of LANE_ALIGN_STATUS with it running.
//               reg_sb compares both registers with the control model when the link is idle.

class sot_err_test extends ctrl_base_test;

  `uvm_component_utils(sot_err_test)

  localparam logic [31:0] ABORT_MASK = 32'h0000_0F08;   // abort_lane_sync_seen, abort_sync_err

  function new(string name, uvm_component parent);
    super.new(name, parent);
  endfunction

  virtual task test_body();
    logic [3:0]  m    = 4'((1 << lanes) - 1);
    int unsigned last = lanes - 1;
    logic [31:0] ls   = stop_bits(m);
    logic [31:0] las;
    wait (rst_checked);
    bring_up('0, 1'b0);

    `uvm_info("SOT_ERR", "errsoths on each lane", UVM_LOW)
    for (int unsigned x = 0; x < lanes; x++) begin
      send(csi2_short_pkt(2'd0, 6'h08, 16'(x)), 4'(1 << x));
      #(2000.0);
      ls[8 * x + 1] = 1'b1;
      expect_reg(env.ral.lane_status, ls, $sformatf("after errsoths on lane %0d", x));
    end
    send(csi2_short_pkt(2'd0, 6'h08, 16'h0011), '0, '0, 4'(1 << last));
    #(2000.0);
    expect_reg(env.ral.lane_status, ls, "after errsoths held on the last lane");

    `uvm_info("SOT_ERR", $sformatf("errsotsynchs on lane %0d", last), UVM_LOW)
    send(csi2_short_pkt(2'd0, 6'h08, 16'h00FF), '0, 4'(1 << last));
    #(2000.0);
    ls[8 * last + 2] = 1'b1;
    las = {20'd0, m & ~4'(1 << last), 8'h08};
    expect_reg(env.ral.lane_status, ls, "after errsotsynchs");
    expect_reg(env.ral.lane_align_status, las, "after errsotsynchs", ABORT_MASK);

    `uvm_info("SOT_ERR", "errsotsynchs on a lane that gives its bytes", UVM_LOW)
    send(csi2_short_pkt(2'd0, 6'h08, 16'h0F0F), '0, 4'(1 << last), '0, 4'(1 << last));
    #(2000.0);
    expect_reg(env.ral.lane_status, ls, "after errsotsynchs with bytes");
    expect_reg(env.ral.lane_align_status, las, "after errsotsynchs with bytes", ABORT_MASK);

    `uvm_info("SOT_ERR", "errsotsynchs on every lane", UVM_LOW)
    send(csi2_short_pkt(2'd0, 6'h08, 16'h00F0), '0, m);
    #(2000.0);
    for (int unsigned x = 0; x < lanes; x++) ls[8 * x + 2] = 1'b1;
    expect_reg(env.ral.lane_status, ls, "after errsotsynchs on every lane");
    expect_reg(env.ral.lane_align_status, 32'h08, "after errsotsynchs on every lane", ABORT_MASK);

    `uvm_info("SOT_ERR", "errsoths and errsotsynchs in one burst", UVM_LOW)
    send(csi2_short_pkt(2'd0, 6'h08, 16'h0FF0), 4'b0001, 4'(1 << last));
    flags(24'h08_0600, '0, "errsoths and errsotsynchs in one burst");
    expect_reg(env.ral.lane_status, ls, "after errsoths and errsotsynchs");
    expect_reg(env.ral.lane_align_status, las, "after errsoths and errsotsynchs", ABORT_MASK);

    `uvm_info("SOT_ERR", "errsotsynchs in a line of a frame", UVM_LOW)
    begin
      csi2_pkt q [$];
      frame(frame_h);
      frame_pkts(q, 2'd0);
      foreach (q[i]) send(q[i], '0, (i == 2) ? 4'b0001 : 4'b0000);
      frame(frame_h);
      flags(24'h08_4401, 24'h00_0002, "errsotsynchs in a line of a frame");
      las = {20'd0, m & ~4'b0001, 8'h08};
      ls[2] = 1'b1;
      expect_reg(env.ral.lane_align_status, las, "after errsotsynchs in a line", ABORT_MASK);
    end

    `uvm_info("SOT_ERR", "rxbyteclkhs stopped", UVM_LOW)
    clock(1'b0);
    #(2000.0);
    expect_reg(env.ral.lane_status, ls, "with rxbyteclkhs stopped");
    expect_reg(env.ral.lane_align_status, las, "with rxbyteclkhs stopped", ABORT_MASK);
    if (lanes > 1) lanes_while_stopped();

    `uvm_info("SOT_ERR", "soft_reset with rxbyteclkhs stopped", UVM_LOW)
    soft_reset(1'b1);
    #(500.0);
    soft_reset(1'b0);
    #(2000.0);
    expect_reg(env.ral.lane_status, stop_bits(m), "after soft_reset with rxbyteclkhs stopped");

    `uvm_info("SOT_ERR", "soft_reset with rxbyteclkhs running", UVM_LOW)
    clock(1'b1);
    soft_reset(1'b1);
    #(500.0);
    soft_reset(1'b0);
    #(2000.0);
    expect_reg(env.ral.lane_align_status, 32'h0, "after soft_reset", ABORT_MASK);
    expect_reg(env.ral.lane_status, stop_bits(m), "after soft_reset");
    drain_gsp();
  endtask

  // active_lanes changed with the clock stopped, then restored the same way.
  local task lanes_while_stopped();
    uvm_reg_data_t v;
    int unsigned   code = lane_code(lanes);
    `uvm_info("SOT_ERR", "active_lanes written with rxbyteclkhs stopped", UVM_LOW)
    write_lanes(lane_code(1));
    #(2000.0);
    rd(env.ral.protocol_config, v);
    if (v[11:10] != 2'(code))
      fail($sformatf("active_lanes_applied %0d with rxbyteclkhs stopped, expected %0d",
                     v[11:10], code));
    clock(1'b1);
    wait_applied(lane_code(1));
    clock(1'b0);
    write_lanes(code);
    clock(1'b1);
    wait_applied(code);
    clock(1'b0);
  endtask

endclass
