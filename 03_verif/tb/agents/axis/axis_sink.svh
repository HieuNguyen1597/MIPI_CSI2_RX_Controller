// File        : axis_sink.svh
// Description : ISP side of the handshake. TREADY is set on each rising edge of aclk after the
//               edge, out of reset, by the mode in force:
//               - AXIS_READY_ON: always high (default);
//               - AXIS_READY_RANDOM: high with probability ready_pct percent on each cycle;
//               - AXIS_READY_BURST: high for 1 to high_max cycles, then low for 1 to low_max;
//               - AXIS_READY_TOGGLE: inverted on every cycle.
//               hold_low() holds TREADY low for a time whatever the mode, as an ISP that stalls;
//               hold() holds it low until it is called again with 0.
//               TREADY does not depend on TVALID.

typedef enum int unsigned {
  AXIS_READY_ON, AXIS_READY_RANDOM, AXIS_READY_BURST, AXIS_READY_TOGGLE
} axis_ready_e;

class axis_sink extends uvm_component;

  `uvm_component_utils(axis_sink)

  virtual axis_if vif;
  axis_ready_e    mode      = AXIS_READY_ON;
  int unsigned    ready_pct = 50;
  int unsigned    high_max  = 16;
  int unsigned    low_max   = 16;

  local bit          held;
  local int unsigned left;

  function new(string name, uvm_component parent);
    super.new(name, parent);
  endfunction

  task run_phase(uvm_phase phase);
    vif.tready = 1'b1;
    forever begin
      @(posedge vif.aclk);
      vif.tready <= next_ready();
    end
  endtask

  local function bit next_ready();
    if (held) return 1'b0;
    case (mode)
      AXIS_READY_RANDOM: return ($urandom_range(99) < ready_pct);
      AXIS_READY_TOGGLE: return !vif.tready;
      AXIS_READY_BURST: begin
        if (left == 0) begin
          bit r = !vif.tready;
          left = r ? $urandom_range(high_max, 1) : $urandom_range(low_max, 1);
          left--;
          return r;
        end
        left--;
        return vif.tready;
      end
      default: return 1'b1;
    endcase
  endfunction

  // TREADY low for ns, then back to the mode.
  task hold_low(realtime ns);
    held = 1'b1;
    #(ns);
    held = 1'b0;
  endtask

  function void hold(bit on);
    held = on;
  endfunction

  function void set_mode(axis_ready_e m);
    mode = m;
    left = 0;
  endfunction

endclass
