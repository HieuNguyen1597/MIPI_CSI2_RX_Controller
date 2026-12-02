// File        : phy_ctrl_monitor.svh
// Description : Samples state_main of the PHY on cfg_clk, reports its changes, and keeps the time
//               of the last sample in POWERDWN, where a low rstz holds the PHY.

class phy_ctrl_monitor extends uvm_monitor;

  `uvm_component_utils(phy_ctrl_monitor)

  virtual phy_ctrl_if vif;
  virtual clk_rst_if  clk_vif;
  logic [3:0]         state;
  realtime            t_powerdown;

  function new(string name, uvm_component parent);
    super.new(name, parent);
  endfunction

  task run_phase(uvm_phase phase);
    forever begin
      logic [3:0] s;
      @(posedge clk_vif.cfg_clk);
      s = vif.state_main;
      if (s !== state) `uvm_info("PHY_CTRL", $sformatf("state_main %b", s), UVM_MEDIUM)
      if (s === PHY_ST_POWERDWN) t_powerdown = $realtime;
      state = s;
    end
  endtask

endclass
