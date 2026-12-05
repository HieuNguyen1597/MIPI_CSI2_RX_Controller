// File        : csi2rx_cov.svh
// Description : Functional coverage of the link, the lanes, the packets, the captures, the resets,
//               the clocks and parameters, and the source selection, sampled from what the
//               testbench sends (csi2_tx bursts, AXI4-Lite transactions), from the events
//               predicted by the control model, and from the taps:
//               - cg_link: lanes used x line rate x mode, once per run;
//               - cg_lane: active_lanes x whether dl_enable matches it, at each write of either;
//                 deskew bursts, lane skew and SoT errors of each burst; the cause of each
//                 lane abort (LANE_ALIGN_STATUS bits 5:3) as the control model records it;
//               - cg_pkt: Data Type x Virtual Channel, header errors, CRC errors and word count
//                 cases of each packet sent; Frame Start lost and Frame End lost per channel;
//               - cg_capture: at the end of each capture, linear (one channel) or staggered HDR
//                 (both channels) x vc_exposure_map, how it ended, metadata capture, frame
//                 number check; each EMB_EXTRACT_CFG write, slot x length;
//               - cg_reset: reset type x state at the reset (idle, burst on the link, DMA busy);
//                 for a register write, the state from its acceptance on, since the reset can
//                 take effect before the write response;
//               - cg_clk: clock profile x ASYNC_MM_CLK and the parameter set, once per run;
//                 soft_reset or core_enable cleared during a burst, which flushes the FIFO
//                 between Lane Management and Packet Analyzer;
//               - cg_src: the TPG settings of each TPG frame; each change of tpg_enable x the
//                 frame in flight when it is written.

`uvm_analysis_imp_decl(_cov_tx)
`uvm_analysis_imp_decl(_cov_axil)
`uvm_analysis_imp_decl(_cov_evt)

class csi2rx_cov extends uvm_component;

  `uvm_component_utils(csi2rx_cov)

  uvm_analysis_imp_cov_tx #(csi2_tx_burst, csi2rx_cov) tx_export;
  uvm_analysis_imp_cov_axil #(axil_item, csi2rx_cov)   axil_export;
  uvm_analysis_imp_cov_evt #(csi2rx_evt, csi2rx_cov)   evt_export;
  csi2rx_env_cfg        cfg;
  csi2rx_reg_block      ral;
  csi2rx_ctrl_model     ctrl;
  virtual csi2rx_tap_if tap;
  virtual clk_rst_if    crst;

  // Sampled values.
  local int unsigned cv_lanes, cv_rate;
  local bit          cv_phy;
  local int unsigned cv_code;
  local bit          cv_match;
  local int unsigned cv_lane;
  local int unsigned cv_skew;          // 0 none, 1 one or two byte clocks, 2 usable, 3 above
  local int unsigned cv_sot;           // 0 none, 1 errsoths, 2 held errsoths, 3 errsotsynchs
  local int unsigned cv_abort;
  local int unsigned cv_dt, cv_vc, cv_ecc, cv_wc;
  local bit          cv_long, cv_crc;
  local int unsigned cv_sync;          // 0 Frame Start lost, 1 Frame End lost
  local bit          cv_hdr, cv_map, cv_meta, cv_fn_en, cv_fn_err;
  local int unsigned cv_end;           // 0 received, 1 dropped, 2 dropped on the DMA path only
  local int unsigned cv_slot, cv_len;
  local int unsigned cv_rst, cv_state;
  local realtime     busy_t  = -1.0;   // last sys_clk edge with dma_busy, or with a burst
  local realtime     burst_t = -1.0;
  local int unsigned cv_profile, cv_flush;
  local int unsigned cv_sync_st, cv_axi_w, cv_ecc_lat, cv_n_ext, cv_depth;
  local bit          cv_mm_async;
  local bit          cv_pattern, cv_dual, cv_fmt;
  local int unsigned cv_w, cv_h, cv_hb;
  local bit          cv_vb_long;
  local bit          cv_to_tpg;
  local int unsigned cv_inflight;      // 0 none, 1 sensor frame open, 2 TPG frame open

  // Tracking.
  local bit          sensor_open [2];
  local bit          tpg_open;
  local bit          vc_seen [2];      // Frame Start on VC0, VC1 since the last capture end
  local bit          fn_err_seen;
  local bit          skip_received;
  local bit          soft_q;
  local bit          enable_q = 1'b1;
  local bit          tpg_en_q;

  covergroup cg_link;
    option.per_instance = 1;
    cp_lanes: coverpoint cv_lanes { bins l1 = {1}; bins l2 = {2}; }
    cp_rate: coverpoint cv_rate {
      bins r500  = {500};
      bins r1000 = {1000};
      bins r1500 = {1500};
      bins r1792 = {1792};
    }
    cp_mode: coverpoint cv_phy { bins ppi = {0}; bins phy = {1}; }
    x_link: cross cp_lanes, cp_rate, cp_mode {
      // The PHY model runs at 500, 1000 and 1500 Mb/s only.
      ignore_bins phy_1792 = binsof(cp_rate.r1792) && binsof(cp_mode.phy);
    }
  endgroup

  covergroup cg_lane with function sample(int unsigned kind);
    option.per_instance = 1;
    cp_code: coverpoint cv_code iff (kind == 0) { bins c[] = {[0:3]}; }
    cp_match: coverpoint cv_match iff (kind == 0);
    x_code_match: cross cp_code, cp_match;
    cp_deskew: coverpoint kind { bins deskew = {1}; }
    cp_skew: coverpoint cv_skew iff (kind == 2) {
      bins none = {0}; bins one_two = {1}; bins usable = {2}; bins over = {3};
    }
    cp_lane: coverpoint cv_lane iff (kind == 3) { bins l[] = {0, 1}; }
    cp_sot: coverpoint cv_sot iff (kind == 3) {
      bins errsoths = {1}; bins held = {2}; bins errsotsynchs = {3};
    }
    x_lane_sot: cross cp_lane, cp_sot;
    cp_abort: coverpoint cv_abort iff (kind == 4) {
      bins sync = {3'b001}; bins fifo_full = {3'b010}; bins unarmed = {3'b100};
    }
  endgroup

  covergroup cg_pkt with function sample(int unsigned kind);
    option.per_instance = 1;
    cp_dt: coverpoint cv_dt iff (kind == 0) {
      bins fs = {6'h00}; bins fe = {6'h01}; bins ls = {6'h02}; bins le = {6'h03};
      bins generic = {[6'h08:6'h0F]};
      bins emb = {6'h12};
      bins raw10 = {6'h2B}; bins raw12 = {6'h2C};
      bins other = default;
    }
    cp_vc: coverpoint cv_vc iff (kind == 0) { bins v[] = {[0:3]}; }
    x_dt_vc: cross cp_dt, cp_vc;
    cp_ecc: coverpoint cv_ecc iff (kind == 0) { bins none = {0}; bins one = {1}; bins two = {2}; }
    cp_crc: coverpoint cv_crc iff (kind == 0 && cv_long) { bins wrong = {1}; }
    cp_wc: coverpoint cv_wc iff (kind == 0 && cv_long) {
      bins exact = {0}; bins cut = {1}; bins extra = {2}; bins empty = {3};
    }
    cp_sync: coverpoint cv_sync iff (kind == 1) { bins fs_lost = {0}; bins fe_lost = {1}; }
    cp_sync_vc: coverpoint cv_vc iff (kind == 1) { bins v[] = {0, 1}; }
    x_sync: cross cp_sync, cp_sync_vc;
  endgroup

  covergroup cg_capture with function sample(int unsigned kind);
    option.per_instance = 1;
    cp_hdr: coverpoint cv_hdr iff (kind == 0) { bins linear = {0}; bins hdr = {1}; }
    cp_map: coverpoint cv_map iff (kind == 0);
    x_hdr_map: cross cp_hdr, cp_map;
    cp_end: coverpoint cv_end iff (kind == 0) {
      bins received = {0}; bins dropped = {1}; bins dma_drop = {2};
    }
    cp_meta: coverpoint cv_meta iff (kind == 0);
    cp_fn: coverpoint {cv_fn_en, cv_fn_err} iff (kind == 0) {
      bins off = {2'b00}; bins ok = {2'b10}; bins err = {2'b11};
    }
    cp_slot: coverpoint cv_slot iff (kind == 1) { bins s[] = {0, 1}; }
    cp_len: coverpoint cv_len iff (kind == 1) {
      bins none = {0}; bins part = {[1:3]}; bins four = {4}; bins above = {[5:7]};
    }
    x_slot_len: cross cp_slot, cp_len;
  endgroup

  covergroup cg_reset;
    option.per_instance = 1;
    cp_type: coverpoint cv_rst {
      bins resetn = {0}; bins full_reset = {1}; bins soft_reset = {2}; bins dphy_rst_req = {3};
    }
    cp_state: coverpoint cv_state { bins idle = {0}; bins burst = {1}; bins dma = {2}; }
    x_type_state: cross cp_type, cp_state;
  endgroup

  covergroup cg_clk with function sample(int unsigned kind);
    option.per_instance = 1;
    cp_profile: coverpoint cv_profile iff (kind == 0) {
      bins nom = {0}; bins min = {1}; bins lite50 = {2}; bins lite200 = {3};
    }
    cp_mm: coverpoint cv_mm_async iff (kind == 0);
    x_profile_mm: cross cp_profile, cp_mm;
    cp_sync_stages: coverpoint cv_sync_st iff (kind == 0) { bins s[] = {2, 3}; }
    cp_axi_width: coverpoint cv_axi_w iff (kind == 0) { bins w[] = {32, 64}; }
    cp_ecc_latency: coverpoint cv_ecc_lat iff (kind == 0) { bins l[] = {0, 1}; }
    cp_n_extract: coverpoint cv_n_ext iff (kind == 0) { bins n[] = {[0:2]}; }
    cp_depths: coverpoint cv_depth iff (kind == 0) {
      bins shallow = {0}; bins nominal = {1}; bins deep = {2};
    }
    cp_flush: coverpoint cv_flush iff (kind == 1) {
      bins soft_reset = {0}; bins core_enable = {1};
    }
  endgroup

  covergroup cg_src with function sample(int unsigned kind);
    option.per_instance = 1;
    cp_pattern: coverpoint cv_pattern iff (kind == 0);
    cp_dual: coverpoint cv_dual iff (kind == 0);
    cp_format: coverpoint cv_fmt iff (kind == 0);
    x_format_dual: cross cp_format, cp_dual;
    cp_width: coverpoint cv_w iff (kind == 0) {
      bins narrow = {[8:63]}; bins mid = {[64:255]}; bins wide = {[256:$]};
    }
    cp_height: coverpoint cv_h iff (kind == 0) { bins low = {[8:15]}; bins high = {[16:$]}; }
    cp_hblank: coverpoint cv_hb iff (kind == 0) {
      bins short = {[0:15]}; bins mid = {[16:255]}; bins long = {[256:$]};
    }
    cp_vblank: coverpoint cv_vb_long iff (kind == 0) {
      bins below_height = {0}; bins at_least_height = {1};
    }
    cp_dir: coverpoint cv_to_tpg iff (kind == 1) { bins to_rx = {0}; bins to_tpg = {1}; }
    cp_inflight: coverpoint cv_inflight iff (kind == 1) {
      bins none = {0}; bins sensor = {1}; bins tpg = {2};
    }
    x_switch: cross cp_dir, cp_inflight;
  endgroup

  function new(string name, uvm_component parent);
    super.new(name, parent);
    cg_link    = new();
    cg_lane    = new();
    cg_pkt     = new();
    cg_capture = new();
    cg_reset   = new();
    cg_clk     = new();
    cg_src     = new();
  endfunction

  function void build_phase(uvm_phase phase);
    super.build_phase(phase);
    tx_export   = new("tx_export", this);
    axil_export = new("axil_export", this);
    evt_export  = new("evt_export", this);
  endfunction

  task run_phase(uvm_phase phase);
    sample_run();
    fork
      watch_taps();
      watch_aborts();
      forever begin
        @(negedge crst.resetn);
        if ($realtime > 0.0) reset_at(0);
      end
    join
  endtask

  // Once per run: link, clock profile and the parameters of the build.
  local function void sample_run();
    csi2rx_dut_cfg d = cfg.dut;
    cv_lanes   = cfg.lanes;
    cv_rate    = cfg.tx.rate_mbps;
    cv_phy     = cfg.phy_mode;
    cg_link.sample();
    case (cfg.clk.profile)
      "MIN":     cv_profile = 1;
      "LITE50":  cv_profile = 2;
      "LITE200": cv_profile = 3;
      default:   cv_profile = 0;
    endcase
    cv_mm_async = (d.async_mm_clk != 0);
    cv_sync_st  = d.sync_stages;
    cv_axi_w    = d.axi_data_width;
    cv_ecc_lat  = d.ecc_latency;
    cv_n_ext    = d.n_extract;
    cv_depth    = (d.line_buffer_depth < 2048) ? 0 : ((d.line_buffer_depth > 2048) ? 2 : 1);
    cg_clk.sample(0);
  endfunction

  // TPG frames and their settings, from the taps.
  local task watch_taps();
    forever begin
      @(posedge tap.clk);
      if (tap.dma_busy === 1'b1) busy_t = $realtime;
      if (ctrl.in_burst()) burst_t = $realtime;
      if (tap.sys_resetn !== 1'b1) begin
        tpg_open = 1'b0;
        continue;
      end
      if (tap.active_sel !== 1'b1 || tap.tpg_fvc !== 2'd0) continue;
      if (tap.tpg_fs === 1'b1) begin
        tpg_open   = 1'b1;
        cv_pattern = (ral.tpg_control.tpg_pattern.get_mirrored_value() == 1);
        cv_dual    = (ral.tpg_control.tpg_dual_vc_en.get_mirrored_value() == 1);
        cv_fmt     = (ral.tpg_control.tpg_pixel_format.get_mirrored_value() == 1);
        cv_w       = int'(ral.tpg_resolution.tpg_width.get_mirrored_value());
        cv_h       = int'(ral.tpg_resolution.tpg_height.get_mirrored_value());
        cv_hb      = int'(ral.tpg_blanking.tpg_hblank.get_mirrored_value());
        cv_vb_long = (ral.tpg_blanking.tpg_vblank.get_mirrored_value() >= cv_h);
        cg_src.sample(0);
      end
      if (tap.tpg_fe === 1'b1) tpg_open = 1'b0;
    end
  endtask

  // A new lane abort of the control model. An abort whose cause the model leaves open (either
  // FIFO full or unarmed) is not sampled.
  local task watch_aborts();
    realtime t_q;
    forever begin
      @(posedge tap.clk);
      if (ctrl.abort_seen && ctrl.abort_t != t_q) begin
        t_q = ctrl.abort_t;
        if (ctrl.abort_either) continue;
        cv_abort = int'(ctrl.abort_cause);
        cg_lane.sample(4);
      end
    end
  endtask

  // ------------------------------------------------------------------------------------------
  // Bursts
  // ------------------------------------------------------------------------------------------

  function void write_cov_tx(csi2_tx_burst b);
    int unsigned lo = '1, hi = 0;
    csi2_pkt     p  = b.pkt;
    if (b.deskew) begin
      cg_lane.sample(1);
      return;
    end
    for (int x = 0; x < b.lanes; x++) begin
      if (b.skew[x] < lo) lo = b.skew[x];
      if (b.skew[x] > hi) hi = b.skew[x];
      cv_lane = x;
      cv_sot  = b.err_sync[x] ? 3 : (b.err_sot_hold[x] ? 2 : (b.err_sot[x] ? 1 : 0));
      if (cv_sot != 0) cg_lane.sample(3);
    end
    // The usable depth of the PHY Delay FIFO is SKEW_DEPTH - FIFO_AF_MARGIN.
    cv_skew = (hi == lo) ? 0 : ((hi - lo <= 2) ? 1 :
              ((hi - lo < cfg.dut.skew_depth - cfg.dut.fifo_af_margin) ? 2 : 3));
    cg_lane.sample(2);
    if (p == null) return;
    cv_dt   = p.dt;
    cv_vc   = p.vc;
    cv_ecc  = (p.ecc_errors() > 2) ? 2 : p.ecc_errors();
    cv_long = !p.is_short();
    cv_crc  = (p.crc_xor != '0);
    cv_wc   = (p.trunc != 0) ? 1 : ((p.extra.size() != 0) ? 2 : ((p.payload.size() == 0) ? 3 : 0));
    cg_pkt.sample(0);
    if (p.ecc_errors() > 1 || !p.is_short() || p.vc > 2'd1) return;
    if (p.dt == CSI2_DT_FS) begin
      if (sensor_open[p.vc[0]]) begin
        cv_sync = 1;
        cg_pkt.sample(1);
      end
      sensor_open[p.vc[0]] = 1'b1;
      vc_seen[p.vc[0]] = 1'b1;
    end
    else if (p.dt == CSI2_DT_FE) begin
      if (!sensor_open[p.vc[0]]) begin
        cv_sync = 0;
        cg_pkt.sample(1);
      end
      sensor_open[p.vc[0]] = 1'b0;
    end
  endfunction

  // ------------------------------------------------------------------------------------------
  // Register writes
  // ------------------------------------------------------------------------------------------

  // Writes with all byte strobes, as the testbench issues them.
  function void write_cov_axil(axil_item t);
    uvm_reg rg;
    if (t.kind != AXIL_WRITE || t.resp !== AXIL_OKAY) return;
    rg = ral.default_map.get_reg_by_offset(t.addr);
    if (rg == null) return;
    if (rg == ral.core_config) begin
      if (t.data[2]) begin
        reset_at(1, t.t_req);
        soft_q   = 1'b0;
        enable_q = 1'b1;
        return;
      end
      if (t.data[1] && !soft_q) begin
        reset_at(2, t.t_req);
        if (ctrl.in_burst()) flush_at(0);
      end
      else if (!t.data[1] && !t.data[0] && enable_q && ctrl.in_burst()) flush_at(1);
      soft_q   = t.data[1];
      enable_q = t.data[0];
    end
    else if (rg == ral.protocol_config)
      lanes_at(t.data[1:0], 4'(ral.phy_config.dl_enable.get_mirrored_value()));
    else if (rg == ral.phy_config) begin
      if (t.data[1]) reset_at(3, t.t_req);
      lanes_at(2'(ral.protocol_config.active_lanes.get_mirrored_value()), t.data[6:3]);
    end
    else if (rg == ral.tpg_control) begin
      if (t.data[0] != tpg_en_q) begin
        cv_to_tpg   = t.data[0];
        cv_inflight = tpg_open ? 2 : ((sensor_open[0] || sensor_open[1]) ? 1 : 0);
        cg_src.sample(1);
      end
      tpg_en_q = t.data[0];
    end
    else if (rg == ral.emb_extract_cfg0 || rg == ral.emb_extract_cfg1) begin
      cv_slot = (rg == ral.emb_extract_cfg1);
      cv_len  = t.data[2:0];
      cg_capture.sample(1);
    end
  endfunction

  // active_lanes code and dl_enable: the lanes of the code, within those built, are the lanes
  // enabled.
  local function void lanes_at(logic [1:0] code, logic [3:0] dl);
    int unsigned n     = (code == 2'd3) ? 4 : code + 1;
    logic [3:0]  built = cfg.dut.lanes_built();
    cv_code  = code;
    cv_match = ((dl & built) == (4'((1 << n) - 1) & built));
    cg_lane.sample(0);
  endfunction

  // t0: time of the register write, negative for resetn.
  local function void reset_at(int unsigned kind, realtime t0 = -1.0);
    cv_rst = kind;
    if (t0 < 0.0) cv_state = (tap.dma_busy === 1'b1) ? 2 : (ctrl.in_burst() ? 1 : 0);
    else cv_state = (busy_t >= t0) ? 2 : ((burst_t >= t0) ? 1 : 0);
    cg_reset.sample();
    if (kind <= 1) begin
      soft_q   = 1'b0;
      enable_q = 1'b1;
      tpg_en_q = 1'b0;
    end
    if (kind != 3) begin
      sensor_open = '{default: 1'b0};
      vc_seen     = '{default: 1'b0};
      fn_err_seen = 1'b0;
    end
  endfunction

  local function void flush_at(int unsigned kind);
    cv_flush = kind;
    cg_clk.sample(1);
  endfunction

  // ------------------------------------------------------------------------------------------
  // Predicted events
  // ------------------------------------------------------------------------------------------

  // A capture ends with event 14 (dropped; "on the DMA path" when only the DMA dropped it, then
  // followed by 15) or with event 15 alone.
  function void write_cov_evt(csi2rx_evt e);
    case (e.id)
      23: fn_err_seen = 1'b1;
      14: begin
        skip_received = has(e.what, "DMA path");
        capture_end(skip_received ? 2 : 1);
      end
      15: begin
        if (!skip_received) capture_end(0);
        skip_received = 1'b0;
      end
      default: ;
    endcase
  endfunction

  local function void capture_end(int unsigned how);
    cv_hdr    = vc_seen[0] && vc_seen[1];
    cv_map    = (ral.protocol_config.vc_exposure_map.get_mirrored_value() == 1);
    cv_end    = how;
    cv_meta   = (ral.metadata_dt_config.metadata_capture_en.get_mirrored_value() == 1);
    cv_fn_en  = (ral.metadata_dt_config.fnum_check_en.get_mirrored_value() == 1);
    cv_fn_err = fn_err_seen;
    cg_capture.sample(0);
    vc_seen     = '{default: 1'b0};
    fn_err_seen = 1'b0;
  endfunction

  local function bit has(string s, string sub);
    for (int i = 0; i + sub.len() <= s.len(); i++)
      if (s.substr(i, i + sub.len() - 1) == sub) return 1'b1;
    return 1'b0;
  endfunction

endclass
