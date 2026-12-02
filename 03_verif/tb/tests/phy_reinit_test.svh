// File        : phy_reinit_test.svh
// Description : Re-initialisation of the D-PHY during operation (MAS 9.1 steps 2 to 6 and 12 to
//               13 again), in PHY or PPI mode on +LANES lanes, with the stream path enabled.
//               Twice: frames are received, the clock lane goes back to LP-11, then
//               PHY_CONFIG.dphy_rst_req. Checks:
//               - phy_core_rst pulse of at least PHY_RST_CYCLES lite_aclk cycles;
//               - CORE_STATUS.reset_in_progress clears, and Stop State comes back on the clock
//                 lane and the active lanes;
//               - IRQ_STATUS.stop_state is set by the new Stop State of the clock lane;
//               - the configuration is kept: active_lanes_applied, and the frames after the
//                 clock lane is back in High-Speed mode are received whole.
//               irq_checker checks that no event is recorded while the PHY reset is in progress.

class phy_reinit_test extends ctrl_base_test;

  `uvm_component_utils(phy_reinit_test)

  localparam logic [23:0] F_STOP = 24'h00_0800;

  function new(string name, uvm_component parent);
    super.new(name, parent);
    ppi_only = 1'b0;
  endfunction

  virtual task test_body();
    wait (rst_checked);
    bring_up('0, 1'b1);
    repeat (2) frame(frame_h);
    for (int k = 0; k < 2; k++) begin
      `uvm_info("REINIT", $sformatf("re-initialisation %0d", k + 1), UVM_LOW)
      wr(env.ral.irq_status, 32'h00FF_FFFF);
      clock(1'b0);
      fork
        check_phy_rst_pulse("dphy_rst_req during operation");
        run_steps(2, 3);
      join
      run_steps(6, 6);
      flags(F_STOP, '0, $sformatf("Stop State after re-initialisation %0d", k + 1));
      run_steps(12, 13);
      repeat (2) frame(frame_h);
    end
  endtask

  local task run_steps(int unsigned first, int unsigned last);
    vseq.first_step = first;
    vseq.last_step  = last;
    vseq.start(null);
  endtask

endclass
