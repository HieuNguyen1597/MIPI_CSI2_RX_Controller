// File        : phy_ctrl_agent.svh
// Description : phy_ctrl agent. Takes "vif", "clk_vif" and "cfg" from the configuration database.

class phy_ctrl_agent extends uvm_agent;

  `uvm_component_utils(phy_ctrl_agent)

  uvm_sequencer #(phy_ctrl_item) sqr;
  phy_ctrl_driver                drv;
  phy_ctrl_monitor               mon;
  phy_ctrl_cfg                   cfg;
  virtual phy_ctrl_if            vif;
  virtual clk_rst_if             clk_vif;

  function new(string name, uvm_component parent);
    super.new(name, parent);
  endfunction

  function void build_phase(uvm_phase phase);
    super.build_phase(phase);
    if (!uvm_config_db #(virtual phy_ctrl_if)::get(this, "", "vif", vif))
      `uvm_fatal("NOVIF", "phy_ctrl_if not set")
    if (!uvm_config_db #(virtual clk_rst_if)::get(this, "", "clk_vif", clk_vif))
      `uvm_fatal("NOVIF", "clk_rst_if not set")
    if (!uvm_config_db #(phy_ctrl_cfg)::get(this, "", "cfg", cfg))
      `uvm_fatal("NOCFG", "phy_ctrl_cfg not set")
    sqr = uvm_sequencer #(phy_ctrl_item)::type_id::create("sqr", this);
    drv = phy_ctrl_driver::type_id::create("drv", this);
    mon = phy_ctrl_monitor::type_id::create("mon", this);
  endfunction

  function void connect_phase(uvm_phase phase);
    drv.seq_item_port.connect(sqr.seq_item_export);
    drv.vif     = vif;
    drv.cfg     = cfg;
    mon.vif     = vif;
    mon.clk_vif = clk_vif;
  endfunction

endclass
