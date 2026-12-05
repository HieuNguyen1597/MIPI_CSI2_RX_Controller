// File        : axis_monitor.svh
// Description : Publishes every AXI4-Stream transfer, sampled on the rising edge of aclk out of
//               reset. Errors: TVALID unknown out of reset, and TVALID falling or TDATA, TKEEP,
//               TLAST, TUSER or TID changing while a beat waits for TREADY. isp_reset is set by
//               a test while the sink is reset with the IP by software (soft_reset forces TVALID
//               low, MAS 6.14): the beat waiting is dropped, with no error.
//               Self-check: with fault set, the next cycle in which a beat waits is taken as if
//               TVALID were low, fault times.

class axis_monitor extends uvm_monitor;

  `uvm_component_utils(axis_monitor)

  virtual axis_if                vif;
  uvm_analysis_port #(axis_beat) ap;
  int unsigned                   fault;
  bit                            isp_reset;

  local int unsigned n_beats;
  local int unsigned n_unknown;
  local int unsigned n_unstable;
  local int unsigned stall;
  local bit          waiting;
  local logic [22:0] held;

  function new(string name, uvm_component parent);
    super.new(name, parent);
  endfunction

  function void build_phase(uvm_phase phase);
    super.build_phase(phase);
    ap = new("ap", this);
  endfunction

  task run_phase(uvm_phase phase);
    logic valid;
    forever begin
      @(posedge vif.aclk);
      if (vif.aresetn !== 1'b1 || isp_reset) begin
        waiting = 1'b0;
        stall   = 0;
        continue;
      end
      if ($isunknown(vif.tvalid)) begin
        if (n_unknown++ == 0)
          `uvm_error("AXIS_MON", $sformatf("TVALID is %b out of reset", vif.tvalid))
        continue;
      end
      valid = vif.tvalid;
      if (waiting && fault != 0) begin
        fault--;
        valid = 1'b0;
      end
      if (waiting && (valid !== 1'b1 || payload() !== held) && n_unstable++ < 10)
        `uvm_error("AXIS_MON", $sformatf("beat changed before TREADY: was %06h, now TVALID %b %06h",
                                         held, valid, payload()))
      waiting = (vif.tvalid === 1'b1 && vif.tready !== 1'b1);
      held    = payload();
      if (waiting) stall++;
      if (vif.tvalid === 1'b1 && vif.tready === 1'b1) begin
        publish();
        stall = 0;
      end
    end
  endtask

  local function logic [22:0] payload();
    return {vif.tid, vif.tuser, vif.tlast, vif.tkeep, vif.tdata};
  endfunction

  local function void publish();
    axis_beat b = axis_beat::type_id::create("beat");
    b.data = vif.tdata;
    b.keep = vif.tkeep;
    b.last = vif.tlast;
    b.user = vif.tuser;
    b.tid  = vif.tid;
    b.stall = stall;
    n_beats++;
    `uvm_info("AXIS_MON", b.convert2string(), UVM_DEBUG)
    ap.write(b);
  endfunction

  function void report_phase(uvm_phase phase);
    `uvm_info("AXIS_MON", $sformatf("%0d transfers", n_beats), UVM_LOW)
  endfunction

endclass
