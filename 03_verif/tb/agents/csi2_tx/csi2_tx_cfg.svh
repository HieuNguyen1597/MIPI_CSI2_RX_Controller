// File        : csi2_tx_cfg.svh
// Description : Configuration of the csi2_tx agent: data lanes used, line rate and line timing in
//               ns, all within the D-PHY v1.1 limits at 500 to 1500 Mb/s. The PPI mode settings
//               reproduce the PPI of the PHY model (Simulation Environment Specification, PPI
//               mode); the PPI driver uses the line timing as well, so that a burst takes the
//               same time in both modes.

class csi2_tx_cfg extends uvm_object;

  `uvm_object_utils(csi2_tx_cfg)

  int unsigned lanes         = 1;
  int unsigned rate_mbps     = 1500;
  real         t_lpx         = 100.0;
  real         t_clk_prepare = 60.0;
  real         t_clk_zero    = 300.0;
  real         t_clk_pre     = 1000.0;
  real         t_clk_trail   = 80.0;
  real         t_hs_prepare  = 60.0;    // plus 5 UI
  real         t_hs_zero     = 200.0;
  real         t_hs_trail    = 80.0;
  real         t_hs_exit     = 200.0;

  // PPI mode. ppi_mode selects the PPI driver instead of the pad driver.
  bit          ppi_mode;
  // Stop State: reported stop_state_ns after phy_core_rst falls, on the lanes enabled. With
  // phy_state = 0 the driver leaves stopstate and cl_stopstate to the test.
  bit          phy_state     = 1'b1;
  real         stop_state_ns = 10_000.0;
  // stopstate falls this long after LP-01 and rises this long after rxactivehs falls.
  real         stop_fall_ns  = 26.0;
  real         stop_rise_ns  = 26.0;
  // Byte clocks from the end of the sync sequence on the line to the rise of rxactivehs, then
  // from there to rxsynchs, and from rxsynchs to the first byte with rxvalidhs.
  int unsigned active_lat    = 5;
  int unsigned act_to_sync   = 0;
  int unsigned sync_to_data  = 1;
  // Bytes after the last byte sent on the lane with the most bytes, until rxactivehs falls;
  // drawn per burst. A negative value takes the range of the PHY model at the line rate.
  int          trailer_min   = -1;
  int          trailer_max   = -1;
  // PPI mode: trailing bytes added on lane x alone, so that the lanes do not end together.
  int unsigned trail_extra [4] = '{default: 0};

  function new(string name = "csi2_tx_cfg");
    super.new(name);
  endfunction

  // Unit interval in ns, rounded to 1 fs.
  function realtime ui_ns();
    longint unsigned ui_fs = (64'd1000000000 + rate_mbps / 2) / rate_mbps;
    return ui_fs / 1.0e6;
  endfunction

  // Trailing bytes of the PHY model on the lane with the most bytes: 7 to 9, 15 or 16, and 23 or
  // 24 at 500, 1000 and 1500 Mb/s, about 120 ns of trail; other rates scale the 1500 Mb/s range.
  function void trailer_range(output int unsigned lo, output int unsigned hi);
    case (rate_mbps)
      500:     begin lo = 7;  hi = 9;  end
      1000:    begin lo = 15; hi = 16; end
      1500:    begin lo = 23; hi = 24; end
      default: begin
        lo = 23 * rate_mbps / 1500;
        hi = (24 * rate_mbps + 1499) / 1500;
      end
    endcase
    if (trailer_min >= 0) lo = trailer_min;
    if (trailer_max >= 0) hi = trailer_max;
    if (hi < lo) hi = lo;
  endfunction

  // Time from the start of a burst of n_max bytes on its longest lane to the end of T_HS-EXIT,
  // with the trail at its maximum.
  function realtime burst_ns(int unsigned n_max);
    int unsigned lo, hi;
    realtime     ui = ui_ns();
    trailer_range(lo, hi);
    return t_lpx + t_hs_prepare + t_hs_zero + t_hs_trail + t_hs_exit +
           (5 + 16 + 8 * (n_max + hi + active_lat + 2)) * ui;
  endfunction

  function string convert2string();
    int unsigned lo, hi;
    string       s;
    s = $sformatf("csi2_tx: %0d lane(s), %0d Mb/s, %s driver", lanes, rate_mbps,
                  ppi_mode ? "PPI" : "pad");
    if (!ppi_mode) return s;
    trailer_range(lo, hi);
    if (phy_state) s = {s, $sformatf("; Stop State %0.1f us after the PHY reset",
                                     stop_state_ns / 1000.0)};
    else s = {s, "; Stop State set by the test"};
    return {s, $sformatf({"; rxactivehs %0d, rxsynchs +%0d, first byte +%0d byte clocks; ",
                          "%0d to %0d trailing bytes"}, active_lat, act_to_sync, sync_to_data,
                         lo, hi)};
  endfunction

endclass
