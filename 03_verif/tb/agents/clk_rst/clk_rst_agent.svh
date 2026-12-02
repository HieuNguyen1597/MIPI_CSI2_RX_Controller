// File        : clk_rst_agent.svh
// Description : clk_rst agent. Takes "vif" and "cfg" from the configuration database.

class clk_rst_agent extends uvm_agent;

  `uvm_component_utils(clk_rst_agent)

  uvm_sequencer #(clk_rst_item) sqr;
  clk_rst_driver                drv;
  clk_rst_cfg                   cfg;
  virtual clk_rst_if            vif;

  function new(string name, uvm_component parent);
    super.new(name, parent);
  endfunction

  function void build_phase(uvm_phase phase);
    super.build_phase(phase);
    if (!uvm_config_db #(virtual clk_rst_if)::get(this, "", "vif", vif))
      `uvm_fatal("NOVIF", "clk_rst_if not set")
    if (!uvm_config_db #(clk_rst_cfg)::get(this, "", "cfg", cfg))
      `uvm_fatal("NOCFG", "clk_rst_cfg not set")
    sqr = uvm_sequencer #(clk_rst_item)::type_id::create("sqr", this);
    drv = clk_rst_driver::type_id::create("drv", this);
  endfunction

  function void connect_phase(uvm_phase phase);
    drv.seq_item_port.connect(sqr.seq_item_export);
    drv.vif = vif;
    drv.cfg = cfg;
  endfunction

endclass
