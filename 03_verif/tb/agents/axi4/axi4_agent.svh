// File        : axi4_agent.svh
// Description : axi4 agent. Takes "vif" from the configuration database and "cfg" when set;
//               mem is the memory written by the slave, ap carries every burst completed.

class axi4_agent extends uvm_agent;

  `uvm_component_utils(axi4_agent)

  axi4_cfg                        cfg;
  axi4_mem                        mem;
  axi4_slave                      slave;
  axi4_monitor                    mon;
  uvm_analysis_port #(axi4_burst) ap;
  axi4_vif_t                      vif;

  function new(string name, uvm_component parent);
    super.new(name, parent);
  endfunction

  function void build_phase(uvm_phase phase);
    super.build_phase(phase);
    if (!uvm_config_db #(axi4_vif_t)::get(this, "", "vif", vif))
      `uvm_fatal("NOVIF", "axi4_if not set")
    if (!uvm_config_db #(axi4_cfg)::get(this, "", "cfg", cfg))
      cfg = axi4_cfg::type_id::create("cfg");
    mem   = axi4_mem::type_id::create("mem");
    slave = axi4_slave::type_id::create("slave", this);
    mon   = axi4_monitor::type_id::create("mon", this);
  endfunction

  function void connect_phase(uvm_phase phase);
    slave.vif = vif;
    slave.cfg = cfg;
    slave.mem = mem;
    mon.vif   = vif;
    ap        = mon.ap;
  endfunction

endclass
