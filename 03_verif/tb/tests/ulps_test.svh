// File        : ulps_test.svh
// Description : Ultra-Low Power State of the clock lane, in PPI mode on +LANES lanes, with the
//               stream path enabled. Twice: frames are received, the clock lane goes back to
//               LP-11, then the test drives the PPI as the D-PHY does at ULPS entry and exit:
//               - entry: cl_stopstate low, cl_ulpsactivenot and cl_ulpsclknot low, and the data
//                 lanes in use in ULPS too (stopstate low, ulpsactivenot low); PHY_STATUS reads
//                 cl_ulps_line and cl_ulps set, cl_stopstate clear;
//               - during ULPS, init_done low then high is seen in PHY_STATUS, and the escape mode
//                 inputs of the lanes in use change, which the core does not use;
//               - exit: cl_ulpsclknot high (Mark-1), then after the wake-up time
//                 cl_ulpsactivenot high and Stop State on the clock lane and the data lanes;
//                 IRQ_STATUS.stop_state is set and PHY_STATUS reads 0x11.
//               The clock lane then returns to High-Speed mode and the next frames are received
//               whole, with no SoT error and no lane abort.

class ulps_test extends ctrl_base_test;

  `uvm_component_utils(ulps_test)

  localparam logic [23:0] F_STOP  = 24'h00_0800;
  localparam logic [23:0] F_OTHER = 24'h08_0600;  // lane_align_abort, sot errors
  localparam logic [31:0] M_PHY   = 32'h1F;

  function new(string name, uvm_component parent);
    super.new(name, parent);
  endfunction

  virtual task test_body();
    logic [3:0] m = 4'((1 << lanes) - 1);
    wait (rst_checked);
    bring_up('0, 1'b1);
    repeat (2) frame(frame_h);
    for (int k = 0; k < 2; k++) begin
      `uvm_info("ULPS", $sformatf("ULPS entry and exit %0d", k + 1), UVM_LOW)
      clock(1'b0);
      wr(env.ral.irq_status, 32'h00FF_FFFF);
      expect_reg(env.ral.phy_status, 32'h11, "in LP-11", M_PHY);

      ppi_vif.cl_stopstate     = 1'b0;
      ppi_vif.cl_ulpsactivenot = 1'b0;
      ppi_vif.cl_ulpsclknot    = 1'b0;
      ppi_vif.stopstate        = ppi_vif.stopstate & ~m;
      ppi_vif.ulpsactivenot    = ~m;
      #(1000.0);
      expect_reg(env.ral.phy_status, 32'h1A, "in ULPS", M_PHY);

      escape(m);
      ppi_vif.init_done = 1'b0;
      #(1000.0);
      expect_reg(env.ral.phy_status, 32'h0A, "in ULPS with init_done low", M_PHY);
      ppi_vif.init_done = 1'b1;
      escape('0);

      ppi_vif.cl_ulpsclknot = 1'b1;
      #(1000.0);
      expect_reg(env.ral.phy_status, 32'h12, "after Mark-1 on the clock lane", M_PHY);
      #(5000.0);
      ppi_vif.cl_ulpsactivenot = 1'b1;
      ppi_vif.ulpsactivenot    = '1;
      #(100.0);
      ppi_vif.cl_stopstate = 1'b1;
      ppi_vif.stopstate    = ppi_vif.stopstate | m;
      flags(F_STOP, F_OTHER, $sformatf("ULPS exit %0d", k + 1));
      expect_reg(env.ral.phy_status, 32'h11, "after ULPS exit", M_PHY);

      clock(1'b1);
      repeat (2) frame(frame_h);
      flags('0, F_OTHER, $sformatf("frames after ULPS exit %0d", k + 1));
    end
  endtask

  // Escape mode inputs of the lanes of m set to a pattern, or all cleared when m is 0.
  local task escape(logic [3:0] m);
    for (int x = 0; x < 4; x++) begin
      bit on = m[x];
      ppi_vif.rxclkesc[x]     = on;
      ppi_vif.rxlpdtesc[x]    = on;
      ppi_vif.rxulpsesc[x]    = on;
      ppi_vif.rxtriggeresc[x] = on ? 4'($urandom()) : 4'h0;
      ppi_vif.rxdataesc[x]    = on ? 8'($urandom()) : 8'h00;
      ppi_vif.rxvalidesc[x]   = on;
      ppi_vif.erresc[x]       = on;
      ppi_vif.errsyncesc[x]   = on;
      ppi_vif.errcontrol[x]   = on;
    end
    #(500.0);
  endtask

endclass
