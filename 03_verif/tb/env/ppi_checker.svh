// File        : ppi_checker.svh
// Description : Compares the PPI with the bursts sent by csi2_tx, lane by lane and in order:
//               - each burst on a lane in use gives one rxactivehs period with one rxsynchs, no
//                 errsoths or errsotsynchs, and the bytes sent, followed by at most max_trailer
//                 bytes from the end of the burst (the PHY delivers its trail as bytes); with the
//                 SoT errors of the burst, errsoths once or in every sample, or errsotsynchs and
//                 no rxsynchs, with no byte or with the bytes sent; rxskewcalhs only in the
//                 period of a deskew burst, which has no rxsynchs, no SoT error and no byte;
//               - no byte with X or Z bits, no flag or byte outside a period, no period on a lane
//                 that is not in use, no burst left without its period at the end of the test;
//               - from Stop State until phy_core_rst rises, no X or Z on the clock lane outputs
//                 and on the lane outputs of the lanes in use, sampled on sys_clk.
//               The report gives the range of each PPI timing over the matched periods, so that
//               PHY mode and PPI mode can be compared: time from LP-01 to rxactivehs, and in
//               rxbyteclkhs cycles rxactivehs to rxsynchs, rxsynchs to the first byte, cycles
//               without a byte inside the burst, last byte to the fall of rxactivehs, and the
//               trailing bytes.

`uvm_analysis_imp_decl(_tx)
`uvm_analysis_imp_decl(_ppi)

class ppi_checker extends uvm_component;

  `uvm_component_utils(ppi_checker)

  uvm_analysis_imp_tx  #(csi2_tx_burst, ppi_checker) tx_export;
  uvm_analysis_imp_ppi #(ppi_period, ppi_checker)    ppi_export;

  virtual ppi_if     vif;
  virtual clk_rst_if clk_vif;
  int unsigned       lanes       = 1;
  int unsigned       max_trailer = 32;
  // Self-check: the next fault bursts with bytes are compared with their first byte inverted
  // in bit 0.
  int unsigned       fault;

  local csi2_tx_burst exp_q [4][$];
  local int unsigned  n_bursts, n_periods, n_err, n_level_err;
  local real          st_min [string];
  local real          st_max [string];
  local string        st_names [$] = '{"LP-01 to rxactivehs (ns)", "rxactivehs to rxsynchs",
                                       "rxsynchs to first byte", "cycles without byte",
                                       "last byte to rxactivehs low", "trailing bytes"};

  function new(string name, uvm_component parent);
    super.new(name, parent);
  endfunction

  function void build_phase(uvm_phase phase);
    super.build_phase(phase);
    tx_export  = new("tx_export", this);
    ppi_export = new("ppi_export", this);
  endfunction

  function void write_tx(csi2_tx_burst b);
    for (int x = 0; x < b.lanes; x++) exp_q[x].push_back(b);
    n_bursts++;
  endfunction

  function void write_ppi(ppi_period p);
    csi2_tx_burst b;
    csi2_byte_q_t exp;
    int unsigned  n;
    if (p.lane >= lanes) begin
      fail({"activity on a lane not in use: ", p.convert2string()});
      return;
    end
    if (p.outside) begin
      fail({"flag or byte with rxactivehs low: ", p.convert2string()});
      return;
    end
    if (exp_q[p.lane].size() == 0) begin
      fail({"period with no burst sent: ", p.convert2string()});
      return;
    end
    b   = exp_q[p.lane].pop_front();
    exp = b.lane_bytes[p.lane];
    n_periods++;
    if (fault != 0 && !b.deskew && exp.size() != 0) begin
      fault--;
      exp[0] ^= 8'h01;
    end
    if (b.deskew) begin
      if (p.n_skewcal == 0 || p.n_sync != 0 || p.n_errsot != 0 || p.n_errsotsync != 0 ||
          p.bytes.size() != 0)
        fail($sformatf("deskew burst %0d: %s", b.idx, p.convert2string()));
      return;
    end
    if (p.n_skewcal != 0)
      fail($sformatf("burst %0d (%s): rxskewcalhs in a burst with a packet: %s", b.idx,
                     b.pkt.convert2string(), p.convert2string()));
    if (p.n_unknown != 0)
      fail($sformatf("burst %0d lane %0d: %0d bytes with X or Z", b.idx, p.lane, p.n_unknown));
    if (b.err_sync[p.lane]) begin
      if (p.n_sync != 0 || p.n_errsotsync != 1 ||
          (!b.err_sync_data[p.lane] && p.bytes.size() != 0))
        fail($sformatf("burst %0d (%s), errsotsynchs: %s", b.idx, b.pkt.convert2string(),
                       p.convert2string()));
      if (!b.err_sync_data[p.lane]) return;
    end
    else if (p.n_sync != 1 || p.n_errsotsync != 0 ||
        (b.err_sot_hold[p.lane] ? p.n_errsot < 2 : p.n_errsot != 32'(b.err_sot[p.lane])))
      fail($sformatf("burst %0d (%s): %s", b.idx, b.pkt.convert2string(), p.convert2string()));
    if (p.bytes.size() < exp.size()) begin
      fail($sformatf("burst %0d lane %0d: %0d bytes received, %0d sent", b.idx, p.lane,
                     p.bytes.size(), exp.size()));
      return;
    end
    foreach (exp[i])
      if (p.bytes[i] !== exp[i]) begin
        fail($sformatf("burst %0d (%s) lane %0d: byte %0d is %02h, sent %02h", b.idx,
                       b.pkt.convert2string(), p.lane, i, p.bytes[i], exp[i]));
        return;
      end
    n = p.bytes.size() - exp.size();
    if (n > max_trailer)
      fail($sformatf("burst %0d lane %0d: %0d bytes after the last byte sent", b.idx, p.lane, n));
    if (b.err_sync[p.lane] || b.skew[p.lane] != 0) return;
    stat(st_names[0], (p.t_start - b.t_start));
    stat(st_names[1], p.i_sync);
    stat(st_names[2], p.i_first - p.i_sync);
    stat(st_names[3], p.i_last - p.i_first + 1 - p.bytes.size());
    stat(st_names[4], p.i_end - p.i_last - 1);
    stat(st_names[5], n);
  endfunction

  local function void stat(string name, real v);
    if (!st_min.exists(name) || v < st_min[name]) st_min[name] = v;
    if (!st_max.exists(name) || v > st_max[name]) st_max[name] = v;
  endfunction

  task run_phase(uvm_phase phase);
    bit armed;
    forever begin
      @(posedge clk_vif.sys_clk);
      if (vif.phy_core_rst !== 1'b0) armed = 1'b0;
      else if (vif.cl_stopstate === 1'b1) armed = 1'b1;
      if (armed) check_levels();
    end
  endtask

  local function void check_levels();
    logic [3:0] m = 4'((1 << lanes) - 1);
    if ($isunknown({vif.rxbyteclkhs, vif.cl_stopstate, vif.cl_rxclkactivehs, vif.cl_ulpsclknot,
                    vif.cl_ulpsactivenot, vif.init_done}) ||
        $isunknown({vif.stopstate & m, vif.ulpsactivenot & m, vif.rxactivehs & m,
                    vif.rxvalidhs & m, vif.rxsynchs & m, vif.rxskewcalhs & m, vif.errsoths & m,
                    vif.errsotsynchs & m})) begin
      n_level_err++;
      if (n_level_err <= 4)
        fail($sformatf({"X or Z after Stop State: clock lane %b%b%b%b%b%b, stopstate %b ",
                        "rxactivehs %b rxvalidhs %b rxsynchs %b errsoths %b errsotsynchs %b"},
                       vif.rxbyteclkhs, vif.cl_stopstate, vif.cl_rxclkactivehs,
                       vif.cl_ulpsclknot, vif.cl_ulpsactivenot, vif.init_done, vif.stopstate,
                       vif.rxactivehs, vif.rxvalidhs, vif.rxsynchs, vif.errsoths,
                       vif.errsotsynchs));
    end
  endfunction

  local function void fail(string msg);
    n_err++;
    `uvm_error("PPI_CHK", msg)
  endfunction

  function void check_phase(uvm_phase phase);
    for (int x = 0; x < 4; x++)
      if (exp_q[x].size() != 0)
        fail($sformatf("lane %0d: %0d bursts sent and not seen on the PPI", x, exp_q[x].size()));
  endfunction

  function void report_phase(uvm_phase phase);
    `uvm_info("PPI_CHK", $sformatf({"%0d bursts, %0d lane periods matched, %0d samples with X ",
                                    "or Z, %0d errors"}, n_bursts, n_periods, n_level_err, n_err),
              UVM_LOW)
    foreach (st_names[i])
      if (st_min.exists(st_names[i]))
        `uvm_info("PPI_CHK", $sformatf("timing: %s %0.1f to %0.1f", st_names[i],
                                       st_min[st_names[i]], st_max[st_names[i]]), UVM_LOW)
  endfunction

endclass
