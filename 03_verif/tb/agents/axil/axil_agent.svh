// File        : axil_agent.svh
// Description : axil agent. Takes "vif" and "cfg" from the configuration database. The monitor
//               and the checker run in passive mode as well.

class axil_agent extends uvm_agent;

  `uvm_component_utils(axil_agent)

  uvm_sequencer #(axil_item) sqr;
  axil_driver                drv;
  axil_monitor               mon;
  axil_checker               chk;
  axil_cfg                   cfg;
  virtual axil_if            vif;

  function new(string name, uvm_component parent);
    super.new(name, parent);
  endfunction

  function void build_phase(uvm_phase phase);
    super.build_phase(phase);
    if (!uvm_config_db #(virtual axil_if)::get(this, "", "vif", vif))
      `uvm_fatal("NOVIF", "axil_if not set")
    if (!uvm_config_db #(axil_cfg)::get(this, "", "cfg", cfg))
      `uvm_fatal("NOCFG", "axil_cfg not set")
    mon = axil_monitor::type_id::create("mon", this);
    if (cfg.checks_on) chk = axil_checker::type_id::create("chk", this);
    if (cfg.is_active) begin
      sqr = uvm_sequencer #(axil_item)::type_id::create("sqr", this);
      drv = axil_driver::type_id::create("drv", this);
    end
  endfunction

  function void connect_phase(uvm_phase phase);
    mon.vif = vif;
    if (chk != null) chk.vif = vif;
    if (cfg.is_active) begin
      drv.seq_item_port.connect(sqr.seq_item_export);
      drv.vif = vif;
      drv.cfg = cfg;
    end
  endfunction

endclass
