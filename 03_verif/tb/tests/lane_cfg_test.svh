// File        : lane_cfg_test.svh
// Description : active_lanes that selects more lanes than are enabled, in PPI mode, on +LANES
//               lanes (1 or 2) with the stream and DMA paths disabled. The transmitter and
//               dl_enable keep the +LANES lanes of the bring-up; active_lanes then takes each
//               larger value, so that the extra lanes are either not enabled at the D-PHY or not
//               built. For each value, read back from active_lanes_applied:
//               - a short burst with no trailing byte closes before any lane fills its FIFO:
//                 abort_unarmed;
//               - a long burst: abort_fifo_full;
//               each with lane_align_abort, LANE_ABORT_COUNT advanced and abort_lane_sync_seen
//               naming the lanes sent on. The reserved value 10 selects no lane: both bursts are
//               ignored, with no abort and nothing read. active_lanes is then restored and frames
//               are received.

class lane_cfg_test extends ctrl_base_test;

  `uvm_component_utils(lane_cfg_test)

  localparam logic [23:0] F_ABORT = 24'h08_0000;
  localparam logic [31:0] LAS_MASK = 32'h0000_0F7F;

  function new(string name, uvm_component parent);
    super.new(name, parent);
  endfunction

  function void build_phase(uvm_phase phase);
    super.build_phase(phase);
    if (lanes >= 4) `uvm_fatal("CFG", "lane_cfg_test runs on +LANES=1 or +LANES=2")
  endfunction

  virtual task test_body();
    logic [3:0]  m    = 4'((1 << lanes) - 1);
    int unsigned code = lane_code(lanes);
    wait (rst_checked);
    bring_up('0, 1'b0);
    frame(frame_h);
    wr(env.ral.irq_status, 32'h00FF_FFFF);

    for (int unsigned c = code + 1; c <= 3; c++) begin
      `uvm_info("LANE_CFG", $sformatf("active_lanes %0d with %0d lane(s) sent", c, lanes), UVM_LOW)
      write_lanes(c);
      wait_applied(c);
      if (c == 2) begin
        ignored();
        continue;
      end
      trailer(0);
      abort(csi2_short_pkt(2'd0, 6'h08, 16'($urandom())), 3'b100, m, "short burst");
      trailer(-1);
      abort(null_pkt(64), 3'b010, m, "long burst");
    end

    `uvm_info("LANE_CFG", "active_lanes restored", UVM_LOW)
    write_lanes(code);
    wait_applied(code);
    frame(frame_h);
    frame(frame_h);
    flags(24'h00_8000, F_ABORT, "frames after active_lanes is restored");
    drain_gsp();
  endtask

  local task ignored();
    uvm_reg_data_t n0, p0, las;
    rd(env.ral.lane_abort_count, n0);
    rd(env.ral.packet_count, p0);
    rd(env.ral.lane_align_status, las);
    send(csi2_short_pkt(2'd0, 6'h08, 16'($urandom())));
    send(null_pkt(64));
    flags('0, F_ABORT | 24'h00_0110, "bursts with active_lanes 10");
    expect_reg(env.ral.lane_abort_count, n0[31:0], "with active_lanes 10");
    expect_reg(env.ral.packet_count, p0[31:0], "with active_lanes 10");
    expect_reg(env.ral.lane_align_status, las[31:0], "with active_lanes 10", LAS_MASK);
    expect_reg(env.ral.generic_short_packet, 32'h0, "with active_lanes 10");
  endtask

  local task abort(csi2_pkt p, logic [2:0] cause, logic [3:0] synced, string what);
    uvm_reg_data_t n0;
    rd(env.ral.lane_abort_count, n0);
    send(p);
    flags(F_ABORT, 24'h00_0600, what);
    expect_reg(env.ral.lane_align_status, {20'd0, synced, 1'b0, 1'b0, cause, 3'b000}, what,
               LAS_MASK);
    expect_reg(env.ral.lane_abort_count, 32'(n0 + 1), what, 32'h0000_FFFF);
  endtask

endclass
