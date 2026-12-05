// File        : csi2_tx_ppi_driver.svh
// Description : PPI mode: drives the PPI of the DUT as the PHY model does, from the same items as
//               the pad driver and with the same line timing, so that a burst takes the same time.
//               - Stop State: stop_state_ns after phy_core_rst falls, on each lane enabled by
//                 dl_enable and on the clock lane when cl_enable is set; a PHY reset clears it.
//               - Clock lane: at HS entry cl_stopstate falls stop_fall_ns after LP-01; after
//                 T_LPX, T_CLK-PREPARE and T_CLK-ZERO rxbyteclkhs starts at line rate / 8 and
//                 cl_rxclkactivehs rises with its first edge. At exit the clock stops low,
//                 cl_rxclkactivehs falls, and cl_stopstate rises after T_CLK-TRAIL.
//               - Packet: stopstate of the lanes in use falls stop_fall_ns after LP-01. At the time
//                 the sync sequence ends on the line, plus active_lat byte clocks, rxactivehs
//                 rises; rxsynchs pulses act_to_sync cycles later and the first byte comes with
//                 rxvalidhs sync_to_data cycles after that. The bytes are followed by trailing
//                 bytes, the inverse of the last bit sent, until rxactivehs and rxvalidhs fall
//                 together on all lanes; a lane with fewer bytes has more trailing bytes. Lane x
//                 has trail_extra[x] more trailing bytes than the others, ending that much later.
//                 stopstate rises stop_rise_ns later. The item ends T_HS-EXIT after the time the
//                 line would return to LP-11, then gap_ns.
//               - SoT errors of the item: errsoths with rxsynchs, or for the whole burst;
//                 errsotsynchs in place of rxsynchs, the lane then carrying no byte, or its
//                 bytes with err_sync_data.
//               - Lane skew: lane x starts skew[x] byte clocks late, rxactivehs included, and
//                 ends as many byte clocks late.
//               - Deskew burst: rxactivehs on the lanes in use for deskew_bytes byte clocks with
//                 no rxsynchs and no byte; rxskewcalhs rises two byte clocks after rxactivehs,
//                 once the calibration pattern is recognised, and falls with the return of the
//                 lane to Stop State (MAS 6.3).
//               PPI outputs change on the falling edge of rxbyteclkhs, so the DUT samples them on
//               the next rising edge, as it samples the PHY outputs in PHY mode.

class csi2_tx_ppi_driver extends uvm_driver #(csi2_tx_item);

  `uvm_component_utils(csi2_tx_ppi_driver)

  virtual ppi_if                     vif;
  csi2_tx_cfg                        cfg;
  uvm_analysis_port #(csi2_tx_burst) ap;
  realtime                           ui;
  realtime                           t_byte;
  bit                                clk_hs;
  int unsigned                       n_bursts;
  local bit                          stop_req;
  local bit                          ready;       // PHY started up after its reset
  local bit                          clk_busy;    // clock lane out of LP-11
  local logic [3:0]                  dat_busy;    // data lanes out of LP-11

  function new(string name, uvm_component parent);
    super.new(name, parent);
  endfunction

  function void build_phase(uvm_phase phase);
    super.build_phase(phase);
    ap = new("ap", this);
  endfunction

  task run_phase(uvm_phase phase);
    ui       = cfg.ui_ns();
    t_byte   = 8.0 * ui;
    dat_busy = '0;
    if (cfg.phy_state)
      fork
        phy_start_up();
        follow_enables();
      join_none
    forever begin
      seq_item_port.get_next_item(req);
      `uvm_info("CSI2_TX", req.convert2string(), UVM_HIGH)
      case (req.kind)
        CSI2_TX_CLK_HS: if (!clk_hs) clock_hs();
        CSI2_TX_CLK_LP: if (clk_hs) clock_lp();
        CSI2_TX_DESKEW: send_deskew(req);
        default:        send_packet(req);
      endcase
      seq_item_port.item_done();
    end
  endtask

  // ------------------------------------------------------------------------------------------
  // Stop State
  // ------------------------------------------------------------------------------------------

  local function void update_stop();
    if (!cfg.phy_state) return;
    for (int x = 0; x < 4; x++)
      vif.stopstate[x] = ready && vif.dl_enable[x] === 1'b1 && !dat_busy[x];
    vif.cl_stopstate = ready && vif.cl_enable === 1'b1 && !clk_busy;
  endfunction

  // One start-up per release of phy_core_rst; a reset during the start-up restarts it.
  local task phy_start_up();
    forever begin
      ready = 1'b0;
      update_stop();
      wait (vif.phy_core_rst === 1'b0);
      fork
        begin
          #(cfg.stop_state_ns);
          ready = 1'b1;
          update_stop();
        end
        wait (vif.phy_core_rst !== 1'b0);
      join_any
      disable fork;
      wait (vif.phy_core_rst !== 1'b0);
    end
  endtask

  local task follow_enables();
    forever begin
      @(vif.dl_enable or vif.cl_enable);
      update_stop();
    end
  endtask

  // ------------------------------------------------------------------------------------------
  // Clock lane
  // ------------------------------------------------------------------------------------------

  local task clock_hs();
    #(cfg.stop_fall_ns);
    clk_busy = 1'b1;
    update_stop();
    #(cfg.t_lpx + cfg.t_clk_prepare + cfg.t_clk_zero - cfg.stop_fall_ns);
    clk_hs   = 1'b1;
    stop_req = 1'b0;
    fork
      run_clock();
    join_none
    #(cfg.t_clk_pre);
  endtask

  local task run_clock();
    vif.rxbyteclkhs = 1'b1;
    vif.cl_rxclkactivehs = 1'b1;
    while (!(stop_req && vif.rxbyteclkhs === 1'b0)) begin
      #(t_byte / 2.0);
      vif.rxbyteclkhs = !vif.rxbyteclkhs;
    end
    vif.cl_rxclkactivehs = 1'b0;
    #(cfg.t_clk_trail);
    clk_busy = 1'b0;
    update_stop();
    #(cfg.t_hs_exit);
    clk_hs = 1'b0;
  endtask

  local task clock_lp();
    stop_req = 1'b1;
    wait (!clk_hs);
  endtask

  // ------------------------------------------------------------------------------------------
  // Data lanes
  // ------------------------------------------------------------------------------------------

  local function logic [3:0] lane_mask();
    return 4'((1 << cfg.lanes) - 1);
  endfunction

  local task send_packet(csi2_tx_item it);
    csi2_tx_burst b;
    if (!clk_hs) begin
      `uvm_error("CSI2_TX", {"packet with the clock lane not in HS mode: ", it.convert2string()})
      return;
    end
    b       = csi2_tx_burst::type_id::create("burst");
    b.idx   = n_bursts++;
    b.lanes = cfg.lanes;
    b.pkt   = it.pkt;
    csi2_lane_split(it.pkt.get_bytes(), cfg.lanes, b.lane_bytes);
    b.t_start      = $realtime;
    b.t_end        = b.t_start + cfg.burst_ns(b.lane_bytes[0].size());
    b.err_sot      = it.err_sot & lane_mask();
    b.err_sot_hold = it.err_sot_hold & lane_mask();
    b.err_sync     = it.err_sync & lane_mask();
    b.err_sync_data = it.err_sync_data & b.err_sync;
    for (int x = 0; x < 4; x++) b.skew[x] = (x < cfg.lanes) ? it.skew[x] : 0;
    b.t_end += (max_skew(b) + max_extra()) * t_byte;
    cfg.trailer_range(b.trail_lo, b.trail_hi);
    ap.write(b);
    hs_burst(b);
    #(it.gap_ns);
  endtask

  local task hs_burst(csi2_tx_burst b);
    logic [3:0]  m       = lane_mask();
    int unsigned n_zero  = int'($floor(cfg.t_hs_zero / ui)) + 1;
    int unsigned n_trail = int'($floor(cfg.t_hs_trail / ui)) + 1;
    int unsigned n_max   = 0;
    int unsigned lo, hi, n_edge, i_data, n_skew;
    logic [7:0]  fill [4];
    realtime     t_hs, t_end;

    for (int x = 0; x < cfg.lanes; x++) begin
      int unsigned n = b.lane_bytes[x].size();
      if (n > n_max) n_max = n;
      // trail: the inverse of the last bit sent, the MSB of the last byte or of the sync byte
      fill[x] = (n == 0) ? 8'h00 : {8{!b.lane_bytes[x][n - 1][7]}};
    end
    cfg.trailer_range(lo, hi);
    i_data = cfg.act_to_sync + cfg.sync_to_data;
    n_edge = i_data + n_max + $urandom_range(hi, lo);
    n_skew = max_skew(b) + max_extra();

    // LP-01, LP-00, then HS from t_hs; the line returns to LP-11 at t_end.
    t_hs  = $realtime + cfg.t_lpx + cfg.t_hs_prepare + 5.0 * ui;
    t_end = t_hs + (n_zero + 8 + 8 * n_max + n_trail) * ui;
    #(cfg.stop_fall_ns);
    dat_busy |= m;
    update_stop();
    #(t_hs - $realtime + n_zero * ui + 8.0 * ui);
    repeat (cfg.active_lat) @(negedge vif.rxbyteclkhs);

    // A lane with err_sync finds no byte boundary: errsotsynchs instead of rxsynchs, and no byte
    // unless err_sync_data is set for it.
    for (int unsigned j = 0; j <= n_edge + n_skew; j++) begin
      if (j > 0) @(negedge vif.rxbyteclkhs);
      for (int x = 0; x < cfg.lanes; x++) begin
        // i is the sample of lane x; before its start the lane is idle.
        int i    = int'(j) - int'(b.skew[x]);
        int k    = i - int'(i_data);
        bit on   = (i >= 0) && (i < int'(n_edge + cfg.trail_extra[x]));
        bit sync = (i == int'(cfg.act_to_sync));
        bit dead = b.err_sync[x] && !b.err_sync_data[x];
        vif.rxactivehs[x]   = on;
        vif.rxsynchs[x]     = sync && !b.err_sync[x];
        vif.errsotsynchs[x] = sync && b.err_sync[x];
        vif.errsoths[x]     = (sync && b.err_sot[x]) || (on && b.err_sot_hold[x]);
        vif.rxvalidhs[x]    = on && (i >= int'(i_data)) && !dead;
        if (!on || k < 0 || dead) vif.rxdatahs[x] = 8'h00;
        else if (k < b.lane_bytes[x].size()) vif.rxdatahs[x] = b.lane_bytes[x][k];
        else vif.rxdatahs[x] = fill[x];
      end
    end
    #(cfg.stop_rise_ns);
    dat_busy &= ~m;
    update_stop();
    if ($realtime < t_end + cfg.t_hs_exit) #(t_end + cfg.t_hs_exit - $realtime);
  endtask

  local function int unsigned max_skew(csi2_tx_burst b);
    int unsigned n = 0;
    foreach (b.skew[x]) if (b.skew[x] > n) n = b.skew[x];
    return n;
  endfunction

  local function int unsigned max_extra();
    int unsigned n = 0;
    for (int x = 0; x < cfg.lanes; x++) if (cfg.trail_extra[x] > n) n = cfg.trail_extra[x];
    return n;
  endfunction

  local task send_deskew(csi2_tx_item it);
    csi2_tx_burst b;
    logic [3:0]   m = lane_mask();
    if (!clk_hs) begin
      `uvm_error("CSI2_TX", "deskew burst with the clock lane not in HS mode")
      return;
    end
    b         = csi2_tx_burst::type_id::create("burst");
    b.idx     = n_bursts++;
    b.lanes   = cfg.lanes;
    b.deskew  = 1'b1;
    b.t_start = $realtime;
    b.t_end   = b.t_start + cfg.burst_ns(it.deskew_bytes);
    ap.write(b);
    #(cfg.stop_fall_ns);
    dat_busy |= m;
    update_stop();
    #(cfg.t_lpx + cfg.t_hs_prepare + 5.0 * ui + cfg.t_hs_zero - cfg.stop_fall_ns);
    repeat (cfg.active_lat) @(negedge vif.rxbyteclkhs);
    vif.rxactivehs |= m;
    repeat (2) @(negedge vif.rxbyteclkhs);
    vif.rxskewcalhs |= m;
    repeat (it.deskew_bytes) @(negedge vif.rxbyteclkhs);
    vif.rxactivehs &= ~m;
    #(cfg.t_hs_trail + cfg.stop_rise_ns);
    vif.rxskewcalhs &= ~m;
    dat_busy &= ~m;
    update_stop();
    #(cfg.t_hs_exit + it.gap_ns);
  endtask

endclass
