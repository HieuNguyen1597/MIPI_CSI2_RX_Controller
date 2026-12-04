// File        : axis_agent.svh
// Description : axis agent. Takes "vif" from the configuration database; line_ap carries every
//               line received.

class axis_agent extends uvm_agent;

  `uvm_component_utils(axis_agent)

  axis_monitor                   mon;
  axis_sink                      sink;
  axis_line_builder              lines;
  uvm_analysis_port #(axis_line) line_ap;
  virtual axis_if                vif;

  function new(string name, uvm_component parent);
    super.new(name, parent);
  endfunction

  function void build_phase(uvm_phase phase);
    super.build_phase(phase);
    if (!uvm_config_db #(virtual axis_if)::get(this, "", "vif", vif))
      `uvm_fatal("NOVIF", "axis_if not set")
    mon   = axis_monitor::type_id::create("mon", this);
    sink  = axis_sink::type_id::create("sink", this);
    lines = axis_line_builder::type_id::create("lines", this);
  endfunction

  function void connect_phase(uvm_phase phase);
    mon.vif  = vif;
    sink.vif = vif;
    mon.ap.connect(lines.analysis_export);
    line_ap = lines.ap;
  endfunction

endclass
