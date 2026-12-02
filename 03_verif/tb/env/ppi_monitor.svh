// File        : ppi_monitor.svh
// Description : Samples the PPI of the DUT on the rising edge of rxbyteclkhs, as the DUT does, and
//               publishes one ppi_period per lane and rxactivehs period: its rxsynchs, errsoths
//               and errsotsynchs pulses, the samples with rxskewcalhs and the bytes with
//               rxvalidhs. A period opens when
//               rxactivehs rises and closes after the sample where it falls. A flag or a valid
//               byte outside a period is published as a period of its own with outside set.
//               Each period also records, in samples from its first one, the first rxsynchs, the
//               first and last byte, and the sample where rxactivehs is low.

class ppi_period extends uvm_object;

  `uvm_object_utils(ppi_period)

  int unsigned  lane;
  bit           outside;
  realtime      t_start;
  int unsigned  n_sync;
  int unsigned  n_errsot;
  int unsigned  n_errsotsync;
  int unsigned  n_skewcal;
  int unsigned  n_unknown;      // bytes with X or Z bits, stored as 0
  csi2_byte_q_t bytes;
  int           i_sync  = -1;   // samples from the start of the period; -1 if none
  int           i_first = -1;
  int           i_last  = -1;
  int           i_end;

  function new(string name = "ppi_period");
    super.new(name);
  endfunction

  function string convert2string();
    return $sformatf({"lane %0d at %0.3f us: %0d bytes, rxsynchs %0d, errsoths %0d, ",
                      "errsotsynchs %0d, rxskewcalhs %0d"}, lane, t_start / 1000.0,
                     bytes.size(), n_sync, n_errsot, n_errsotsync, n_skewcal);
  endfunction

endclass

class ppi_monitor extends uvm_monitor;

  `uvm_component_utils(ppi_monitor)

  virtual ppi_if                  vif;
  uvm_analysis_port #(ppi_period) ap;

  local ppi_period cur [4];

  function new(string name, uvm_component parent);
    super.new(name, parent);
  endfunction

  function void build_phase(uvm_phase phase);
    super.build_phase(phase);
    ap = new("ap", this);
  endfunction

  task run_phase(uvm_phase phase);
    forever begin
      @(posedge vif.rxbyteclkhs);
      for (int x = 0; x < 4; x++) sample(2'(x));
    end
  endtask

  local function void sample(logic [1:0] x);
    bit active = (vif.rxactivehs[x] === 1'b1);
    bit sync   = (vif.rxsynchs[x] === 1'b1);
    bit esot   = (vif.errsoths[x] === 1'b1);
    bit esync  = (vif.errsotsynchs[x] === 1'b1);
    bit valid  = (vif.rxvalidhs[x] === 1'b1);
    if (cur[x] == null && (active || sync || esot || esync || valid)) begin
      cur[x]         = ppi_period::type_id::create("period");
      cur[x].lane    = x;
      cur[x].outside = !active;
      cur[x].t_start = $realtime;
    end
    if (cur[x] == null) return;
    if (sync && cur[x].i_sync < 0) cur[x].i_sync = cur[x].i_end;
    cur[x].n_sync       += sync;
    cur[x].n_errsot     += esot;
    cur[x].n_errsotsync += esync;
    cur[x].n_skewcal    += (vif.rxskewcalhs[x] === 1'b1);
    if (valid) begin
      if (cur[x].i_first < 0) cur[x].i_first = cur[x].i_end;
      cur[x].i_last = cur[x].i_end;
      if ($isunknown(vif.rxdatahs[x])) begin
        cur[x].n_unknown++;
        cur[x].bytes.push_back(8'h00);
      end
      else
        cur[x].bytes.push_back(vif.rxdatahs[x]);
    end
    if (!active) begin
      `uvm_info("PPI_MON", cur[x].convert2string(), UVM_HIGH)
      ap.write(cur[x]);
      cur[x] = null;
    end
    else
      cur[x].i_end++;
  endfunction

endclass
