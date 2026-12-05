// File        : csi2rx_ctrl_model.svh
// Description : Model of the control side of the core, for interrupts, counters and status. It
//               takes the bursts sent by csi2_tx, the AXI4-Lite writes and the reset of the
//               sys_clk domain (resetn or full_reset), and predicts the events of Interrupt &
//               Error Aggregator (csi2rx_evt on evt_ap):
//               - Lane Management: a burst with errsotsynchs on a lane in use is discarded (lane
//                 abort), and so is a burst sent on fewer lanes than active_lanes selects: with
//                 abort_fifo_full when the lanes that synchronised write SKEW_DEPTH -
//                 FIFO_AF_MARGIN bytes, the trailing bytes included, and with abort_unarmed
//                 otherwise; active_lanes 10 selects no lane, and every burst is then ignored;
//                 a burst whose lanes are skewed by more than the usable depth of the PHY Delay
//                 FIFO is discarded with abort_fifo_full; a deskew burst sets
//                 deskew_burst_seen;
//                 errsoths and errsotsynchs on any lane;
//               - Packet Analyzer (MAS 6.5): header ECC, CRC, Word Count, Data Type classes,
//                 frame state per Virtual Channel, generic short packet FIFO, long packet count;
//                 nothing is read while core_enable is 0, and a burst during which core_enable
//                 was 0 or soft_reset 1 after its first word is not read at all, that word
//                 having been flushed;
//               - Frame Context & Metadata Capture (MAS 6.11): channel contexts and two capture
//                 slots on the sensor path, frame_id, live line count, resolution check and frame
//                 number check;
//               - Control FSM (MAS 6.12): drop on a packet-class cause, on core_enable falling,
//                 and on Line Buffer reaching FULL_WATERMARK or a Format Bridge overflow, with the
//                 flush and its abort beats (TID 0 and 1, published on abort_ap), and restart at
//                 the next lead Frame Start that opens a capture; with stream_follow_dma_drop
//                 set, a capture the DMA drops at its lead Frame Start is marked dropped and
//                 skipped on the stream (skip request on skip_ap);
//               - the Error Capture Unit of MAS 6.13.
//               With dma set, it also drives csi2rx_dma_model with the captures, the channel
//               bindings, the image and embedded lines reaching the pixel path, the record of
//               each channel at its close and the abort requests of Control FSM; a capture
//               dropped on the DMA path (dma_drop) is counted as dropped at its end (MAS 6.12).
//               A burst is applied when it has ended on the line; its events lie between its start
//               and lat_ns after its end. A burst cut by no more than its trailing bytes can be
//               completed by them, so its CRC or Word Count error may not occur.
//               The time at which Line Buffer fills depends on the stalls of the ISP, so the
//               rise of linebuffer_full and the fb_overflow pulse are taken from the core: they
//               are errors unless the test allows them (lbfull_ok, fbovf_ok), and then give the
//               interrupt flag and the drop at the time they occur.
//               cg_drop is sampled at each drop cause and at each capture opened while the DMA
//               runs.
//               Test Pattern Generator: its Frame Start and Frame End while TPG Mux selects it
//               (tpg_fs, tpg_fe, active_sel, taken from the core) drive Capture Tracker with VC0 as
//               the lead channel and the lag channel joining only with tpg_dual_vc_en, with no
//               frame number, no resolution check and no DMA record (MAS 6.11); a change of
//               active_sel ends a capture waiting for its lag channel; linebuffer_full is no
//               cause while the generator is selected. The DMA path of the generator and a
//               sensor Frame Start while it is selected are not modelled.

class csi2rx_ctrl_model extends uvm_subscriber #(csi2_tx_burst);

  `uvm_component_utils(csi2rx_ctrl_model)

  uvm_analysis_imp_axil #(axil_item, csi2rx_ctrl_model) axil_export;
  uvm_analysis_port #(csi2rx_evt)                       evt_ap;
  uvm_analysis_port #(csi2rx_stream_abort)              abort_ap;
  uvm_analysis_port #(csi2rx_stream_abort)              skip_ap;
  csi2rx_reg_block                                      ral;
  csi2rx_dut_cfg                                        dut;
  csi2rx_dma_model                                      dma;
  virtual clk_rst_if                                    crst;
  virtual csi2rx_tap_if                                 tap;
  int unsigned                                          lanes = 1;
  realtime                                              lat_ns = 2000.0;
  realtime                                              tail_ns;
  bit                                                   lbfull_ok;
  bit                                                   fbovf_ok;
  // Self-check: the next predicted event with this identifier is not sent (-1: none).
  int                                                   fault_id = -1;

  // Generic short packet FIFO and the per-lane status, read by reg_sb.
  logic [23:0]  gsp_q [$];
  realtime      gsp_t;          // last change of the FIFO content
  logic [3:0]   lane_sot, lane_sync;
  logic [3:0]   lane_sot_may;   // errsoths held on every byte: the toggle per pulse may alias
  realtime      lane_t;         // last SoT error
  bit           abort_seen;     // a burst has been discarded since the last reset
  logic [3:0]   abort_synced;   // lanes in use with a byte boundary at that abort
  logic [2:0]   abort_cause;    // LANE_ALIGN_STATUS bits 5:3 at that abort
  bit           abort_either;   // abort_fifo_full or abort_unarmed, or both
  realtime      abort_t;
  bit           deskew_seen;    // LANE_ALIGN_STATUS.deskew_burst_seen
  realtime      deskew_t;
  // Counts for frame_count_checker.
  int unsigned  n_ended, n_dropped;

  typedef enum {ST_IDLE, ST_RUN, ST_SKIP} drop_state_e;

  // Drop causes, for cg_drop.
  typedef enum int unsigned {
    CAUSE_ECC, CAUSE_LANE_ABORT, CAUSE_CRC, CAUSE_CUT, CAUSE_CORE_ENABLE, CAUSE_LINE_BUFFER,
    CAUSE_FMTBRIDGE
  } cause_e;

  local csi2_tx_burst burst_q [$];
  local event         reg_written;
  local bit           core_en, soft_rst;
  local realtime      t_gate;   // last time the Reset Gate was seen closed
  local realtime      t_pa_on;  // Packet Analyzer last enabled: core_enable 1, soft_reset 0
  local int unsigned  cur_trail;  // bytes that can follow the last byte of the current burst
  // Packet Analyzer, per channel
  local bit           f_open [2];
  local bit           f_err [2];
  // Capture Tracker
  local bit           c_active [2];
  local bit           c_orphan [2];
  local bit           c_slot [2];
  local bit           s_open [2];
  local bit           s_wait [2];
  local bit           s_drop [2];
  local bit           s_ddrop [2];   // dropped on the DMA path
  local logic [13:0]  s_fid [2];
  local bit           s_last;   // most recently allocated slot
  local logic [13:0]  fid_cnt;
  local logic [15:0]  last_fnum [2];
  local bit           f_fnum [2];    // frame number check failed at the Frame Start
  local logic [15:0]  last_bytes [2];
  local logic [5:0]   last_dt [2];
  local int unsigned  line_cnt [2];
  local bit           w_mm [2];
  local logic [15:0]  exp_w [2], exp_h [2];
  local bit           sync_close;
  local bit           c_tpg [2];     // channel opened by the Test Pattern Generator
  // Control FSM
  local drop_state_e  st;
  local bit           discard [2];
  // Error Capture Unit
  local logic [13:0]  fid_q [2];
  local logic [13:0]  newest, prev;
  local bit           arm_new, arm_prev;
  local logic [31:0]  ecap;
  local bit           ecap_unknown;
  // Current burst, for the event windows
  local realtime      cur_lo, cur_hi;
  local string        cur_what;
  // cg_drop sample values
  local bit           cov_kind;     // 0 drop cause, 1 capture opened with the DMA running
  local cause_e       cov_cause;
  local bit           cov_recov;
  local bit           cov_follow;
  local bit           cov_ddrop;

  covergroup cg_drop;
    option.per_instance = 1;
    cp_cause: coverpoint cov_cause iff (!cov_kind);
    cp_recovery: coverpoint cov_recov iff (!cov_kind);
    // Out of ST_RUN both channels are discarded: a CRC error or a cut burst there is no drop
    // cause, and Line Buffer takes no sensor line, so its full flag cannot rise.
    cx_cause_recovery: cross cp_cause, cp_recovery {
      ignore_bins core = binsof(cp_cause) intersect {CAUSE_CORE_ENABLE} &&
                         binsof(cp_recovery) intersect {1};
      ignore_bins discarded = binsof(cp_cause) intersect {CAUSE_CRC, CAUSE_CUT, CAUSE_LINE_BUFFER}
                              && binsof(cp_recovery) intersect {1};
    }
    cp_follow: coverpoint cov_follow iff (cov_kind);
    cp_dma_drop: coverpoint cov_ddrop iff (cov_kind);
    cx_follow_drop: cross cp_follow, cp_dma_drop;
  endgroup

  function new(string name, uvm_component parent);
    super.new(name, parent);
    cg_drop = new();
  endfunction

  function void build_phase(uvm_phase phase);
    super.build_phase(phase);
    evt_ap      = new("evt_ap", this);
    abort_ap    = new("abort_ap", this);
    skip_ap     = new("skip_ap", this);
    axil_export = new("axil_export", this);
  endfunction

  function void start_of_simulation_phase(uvm_phase phase);
    tail_ns = 0.0;
    reset_all();
  endfunction

  function void write(csi2_tx_burst t);
    burst_q.push_back(t);
  endfunction

  function void write_axil(axil_item t);
    if (t.kind == AXIL_WRITE) -> reg_written;
  endfunction

  task run_phase(uvm_phase phase);
    fork
      // A reset may empty the queue while its head is waited for.
      forever begin
        csi2_tx_burst b;
        wait (burst_q.size() != 0);
        b = burst_q[0];
        if (b.t_end > $realtime) #(b.t_end - $realtime);
        if (burst_q.size() != 0 && burst_q[0] == b) apply(burst_q.pop_front());
      end
      forever begin
        @(reg_written);
        reg_change();
      end
      // resetn or full_reset
      forever begin
        @(negedge tap.sys_resetn);
        burst_q.delete();
        reset_all();
      end
      forever begin
        @(posedge tap.clk);
        if (tap.soft_reset !== 1'b0 || tap.phy_rst_in_progress !== 1'b0) t_gate = $realtime;
      end
      watch_buffers();
      watch_tpg();
    join
  endtask

  // ------------------------------------------------------------------------------------------
  // Resets and register writes
  // ------------------------------------------------------------------------------------------

  local function void reset_all();
    fid_cnt  = '0;
    fid_q    = '{default: '0};
    core_en  = (ral.core_config.core_enable.get_reset() == 1);
    soft_rst = 1'b0;
    t_pa_on  = $realtime;
    soft_reset_state();
    st = core_en ? ST_SKIP : ST_IDLE;
  endfunction

  // State that soft_reset clears. fid_cnt and fid_q are kept.
  local function void soft_reset_state();
    f_open    = '{default: 1'b0};
    f_err     = '{default: 1'b0};
    c_active  = '{default: 1'b0};
    c_orphan  = '{default: 1'b1};
    c_slot    = '{default: 1'b0};
    s_open    = '{default: 1'b0};
    s_wait    = '{default: 1'b0};
    s_drop    = '{default: 1'b0};
    s_ddrop   = '{default: 1'b0};
    s_last    = 1'b1;
    f_fnum    = '{default: 1'b0};
    last_fnum = '{default: '0};
    line_cnt  = '{default: 0};
    w_mm      = '{default: 1'b0};
    discard   = '{default: 1'b1};
    st        = ST_IDLE;
    newest    = '0;
    prev      = '0;
    arm_new   = 1'b1;
    arm_prev  = 1'b0;
    ecap      = '0;
    ecap_unknown = 1'b0;
    gsp_q.delete();
    gsp_t      = $realtime;
    lane_sot   = '0;
    lane_sync  = '0;
    lane_sot_may = '0;
    lane_t     = $realtime;
    abort_seen = 1'b0;
    deskew_seen = 1'b0;
    deskew_t    = $realtime;
  endfunction

  local task reg_change();
    bit ce  = (ral.core_config.core_enable.get_mirrored_value() == 1);
    bit sr  = (ral.core_config.soft_reset.get_mirrored_value() == 1);
    cur_lo   = $realtime - 200.0;
    cur_hi   = $realtime + lat_ns;
    cur_what = "register write";
    if (sr && !soft_rst) begin
      // A burst in progress is ended by Lane Management with one lane abort, at the latest when
      // the burst ends on the line.
      if (burst_q.size() != 0 && burst_q[0].t_start <= $realtime) begin
        if (burst_q[0].t_end + lat_ns > cur_hi) cur_hi = burst_q[0].t_end + lat_ns;
        emit(19, "soft_reset during a burst", 1'b1);
        emit(10, "soft_reset during a burst", 1'b1);
      end
      soft_reset_state();
      if (dma != null) dma.soft_reset();
      burst_q.delete();
    end
    if ((sr || !ce) || (soft_rst || !core_en)) t_pa_on = $realtime;
    soft_rst = sr;
    if (!sr && core_en != ce) begin
      if (!ce) core_disable();
      else if (st == ST_IDLE) st = ST_SKIP;
    end
    core_en = ce;
    if (sr) st = ST_IDLE;
    else if (st == ST_IDLE && ce) st = ST_SKIP;
  endtask

  // Control FSM drops the open captures; Frame Context & Metadata Capture ends every open slot
  // as dropped and detaches both channels.
  local function void core_disable();
    if (st == ST_RUN) begin
      cov_kind  = 1'b0;
      cov_cause = CAUSE_CORE_ENABLE;
      cov_recov = 1'b0;
      cg_drop.sample();
    end
    if (st == ST_RUN && cap_busy()) flush_captures("core_enable cleared");
    for (int k = 0; k < 2; k++)
      if (s_open[k]) begin
        s_drop[k] = 1'b1;
        end_slot(k);
      end
    c_active = '{default: 1'b0};
    c_orphan = '{default: 1'b1};
    f_open   = '{default: 1'b0};
    f_err    = '{default: 1'b0};
    discard  = '{default: 1'b1};
    st       = ST_IDLE;
  endfunction

  // ------------------------------------------------------------------------------------------
  // Bursts
  // ------------------------------------------------------------------------------------------

  local function void apply(csi2_tx_burst b);
    csi2_pkt     p     = b.pkt;
    int unsigned code  = 32'(ral.protocol_config.active_lanes.get_mirrored_value());
    int unsigned act   = (code == 3) ? 4 : code + 1;
    // The first word reaches the FIFO some 400 ns after the start of the burst.
    bit          pa_on = core_en && t_pa_on < b.t_start + 200.0;
    // A deskew burst carries no packet and no event; Lane Management only records it.
    if (b.deskew) begin
      if (!soft_rst && code != 2) deskew_seen = 1'b1;
      deskew_t = $realtime;
      return;
    end
    cur_lo    = b.t_start;
    cur_hi    = b.t_end + lat_ns;
    cur_what  = p.convert2string();
    cur_trail = extra_bytes(b);
    // While soft_reset is 1 the core ignores the burst and holds the SoT flags clear.
    if (soft_rst) begin
      if ((b.err_sot | b.err_sot_hold) != '0) emit(9, "errsoths in soft reset", 1'b1);
      if (b.err_sync != '0) emit(10, "errsotsynchs in soft reset", 1'b1);
      return;
    end
    if ((b.err_sot | b.err_sot_hold) != '0) begin
      emit(9, "errsoths", 1'b0, '0, b.err_sot_hold != '0);
      lane_sot     |= b.err_sot | b.err_sot_hold;
      lane_sot_may |= b.err_sot_hold;
      lane_t        = $realtime;
    end
    if (b.err_sync != '0) begin
      emit(10, "errsotsynchs");
      emit(19, "burst discarded");
      lane_sync   |= b.err_sync;
      lane_t       = $realtime;
      abort_seen   = 1'b1;
      abort_synced = lane_mask() & ~b.err_sync;
      abort_cause  = 3'b001;
      abort_either = 1'b0;
      abort_t      = $realtime;
      if (pa_on) lane_abort();
      return;
    end
    if (code == 2) return;
    if (act > b.lanes) begin
      unarmed_abort(b);
      if (pa_on) lane_abort();
      return;
    end
    if (skew_abort(b, act)) begin
      if (pa_on) lane_abort();
      return;
    end
    if (!pa_on || p == null) return;
    packet(p);
  endfunction

  // Bytes the PHY can deliver after the last byte sent: every lane carries the bytes of the
  // longest lane and the trail.
  local function int unsigned extra_bytes(csi2_tx_burst b);
    int unsigned n = 0;
    for (int x = 0; x < b.lanes; x++) n += b.lane_bytes[x].size();
    return b.lanes * (b.lane_bytes[0].size() + b.trail_hi) - n;
  endfunction

  // A lane of active_lanes never becomes active, so the burst cannot be armed: fifo_full once
  // the lanes that synchronised hold SKEW_DEPTH - FIFO_AF_MARGIN bytes, the burst closing first
  // otherwise. Each of these lanes writes the bytes of the longest lane and the trail.
  local function void unarmed_abort(csi2_tx_burst b);
    int unsigned usable = dut.skew_depth - dut.fifo_af_margin;
    int unsigned n      = b.lane_bytes[0].size();
    emit(19, "burst not armed");
    abort_seen   = 1'b1;
    abort_synced = lane_mask();
    abort_either = (n + b.trail_lo < usable) && (n + b.trail_hi >= usable);
    abort_cause  = (n + b.trail_lo >= usable) ? 3'b010 : 3'b100;
    abort_t      = $realtime;
  endfunction

  // Lanes skewed by up to 2 byte clocks, or by up to SKEW_DEPTH - FIFO_AF_MARGIN - 3, are
  // aligned: the last lane synchronises before the earliest lane fills its FIFO to the threshold.
  // A lane skewed by SKEW_DEPTH - FIFO_AF_MARGIN + 4 byte clocks or more from the earliest lane
  // synchronises after the lanes that did fill their FIFO to the threshold: abort_fifo_full,
  // with those lanes synchronised. A skew between the two, or a packet too short to fill the
  // FIFO, is not modelled.
  local function bit skew_abort(csi2_tx_burst b, int unsigned act);
    int unsigned usable = dut.skew_depth - dut.fifo_af_margin;
    int unsigned mn     = b.skew[0];
    logic [3:0]  near   = '0;
    logic [3:0]  far    = '0;
    for (int x = 1; x < int'(act); x++) if (b.skew[x] < mn) mn = b.skew[x];
    for (int x = 0; x < int'(act); x++) begin
      if (b.skew[x] <= mn + 2 || b.skew[x] + 3 <= mn + usable) near[x] = 1'b1;
      else if (b.skew[x] >= mn + usable + 4) far[x] = 1'b1;
      else `uvm_fatal("CTRL_MODEL", $sformatf("lane %0d skewed by %0d byte clocks: not modelled",
                                              x, b.skew[x] - mn))
    end
    if (far == '0) return 1'b0;
    if (b.lane_bytes[0].size() < usable + 4)
      `uvm_fatal("CTRL_MODEL", "skewed packet too short to fill the PHY Delay FIFO")
    emit(19, "lanes skewed beyond the PHY Delay FIFO");
    abort_seen   = 1'b1;
    abort_synced = near;
    abort_cause  = 3'b010;
    abort_either = 1'b0;
    abort_t      = $realtime;
    return 1'b1;
  endfunction

  // The abort marker reaches Packet Analyzer: error on every open frame, ERROR_CAPTURE with no
  // channel, and a packet-class drop cause.
  local function void lane_abort();
    ecu_cap();
    for (int v = 0; v < 2; v++) if (f_open[v]) f_err[v] = 1'b1;
    ecu_trigger(1'b0, 1'b0);
    drop_cause(2'b11, CAUSE_LANE_ABORT);
  endfunction

  local function void packet(csi2_pkt p);
    int unsigned ecc = p.ecc_errors();
    bit          v   = p.vc[0];
    ecu_cap();
    if (ecc > 1) begin
      emit(6, "uncorrectable header");
      ecu_trigger(1'b0, 1'b0);
      drop_cause(2'b11, CAUSE_ECC);
      return;
    end
    if (ecc == 1) emit(5, "corrected header");
    if (p.is_short()) begin
      if (p.vc > 2'd1) return;
      case (p.dt)
        CSI2_DT_FS: frame_start(v, p.data);
        CSI2_DT_FE: frame_end(v);
        6'h08, 6'h09, 6'h0A, 6'h0B, 6'h0C, 6'h0D, 6'h0E, 6'h0F: short_packet(p);
        default: ;
      endcase
      ecu_cap();
      return;
    end
    emit(CSI2RX_EV_PACKET, "long packet");
    if (p.vc > 2'd1) return;
    long_packet(p, v);
  endfunction

  local function void long_packet(csi2_pkt p, bit v);
    logic [5:0]  mdt     = 6'(ral.metadata_dt_config.metadata_dt.get_mirrored_value());
    bit          cap_en  = (ral.metadata_dt_config.metadata_capture_en.get_mirrored_value() == 1);
    bit          emb     = (p.dt == mdt) && cap_en;
    bit          image   = !emb && (p.dt == CSI2_DT_RAW10 || p.dt == CSI2_DT_RAW12) &&
                           !(p.dt == mdt && !cap_en);
    bit          silent  = (p.dt == mdt) && !cap_en && !(p.dt inside {6'h10, 6'h11, 6'h2B, 6'h2C});
    bit          unsup   = !emb && !image && !silent && !(p.dt inside {6'h10, 6'h11});
    bit          cut     = (p.trunc != 0);
    bit          maybe   = cut && p.trunc <= cur_trail;
    bit          crc_err = cut ? maybe : (p.crc_xor != '0);
    bit          wc_err  = cut;
    // A Word Count of 0 gives no payload beat, so no line end.
    bit          line    = image && f_open[v] && !discard[v] && !cut && p.payload.size() != 0;
    if (unsup) emit(7, "unsupported Data Type");
    if ((image || emb) && !f_open[v]) begin
      frame_sync_err(v, "long packet with no frame open");
      return;
    end
    if (line) begin
      int unsigned unit = (p.dt == CSI2_DT_RAW10) ? 5 : 3;
      logic [31:0] ref_bytes = (p.dt == CSI2_DT_RAW10) ? (32'(exp_w[v]) * 5) >> 2
                                                        : (32'(exp_w[v]) * 3) >> 1;
      line_cnt[v]++;
      last_bytes[v] = 16'(p.payload.size());
      last_dt[v]    = (p.dt == CSI2_DT_RAW10) ? 6'h2B : 6'h2C;
      if (p.payload.size() != ref_bytes) w_mm[v] = 1'b1;
      if (p.payload.size() % unit != 0) emit(21, "partial pixel unit");
      if (dma != null) begin
        dma_window();
        dma.line(v, p);
      end
    end
    if (emb && f_open[v] && !discard[v] && !cut && p.payload.size() != 0 && dma != null) begin
      dma_window();
      dma.emb(v, p.payload);
    end
    if (crc_err || wc_err) begin
      if (crc_err) emit(4, "CRC", maybe);
      if (wc_err)  emit(8, "burst ended in the packet", maybe);
      if (f_open[v]) f_err[v] = 1'b1;
      if (maybe) ecap_unknown = 1'b1;
      else ecu_trigger(1'b1, v);
      if (!discard[v]) drop_cause(2'b11, wc_err ? CAUSE_CUT : CAUSE_CRC);
    end
  endfunction

  local function void short_packet(csi2_pkt p);
    if (gsp_q.size() >= dut.sp_fifo_depth) begin
      emit(13, "short packet FIFO overflow");
      return;
    end
    gsp_q.push_back({p.data, p.vc, p.dt});
    gsp_t = $realtime;
  endfunction

  // Called by reg_sb for a read of GENERIC_SHORT_PACKET that returned an entry.
  function void gsp_pop();
    if (gsp_q.size() != 0) void'(gsp_q.pop_front());
    gsp_t = $realtime;
  endfunction

  local function void frame_sync_err(bit v, string what);
    emit(v ? 3 : 1, what);
    ecu_trigger(1'b1, v);
  endfunction

  local function void frame_start(bit v, logic [15:0] num);
    bit lead = (v == lead_vc());
    bit fn_err;
    if (f_open[v]) frame_sync_err(v, "Frame Start with the frame open");
    f_open[v] = 1'b1;
    f_err[v]  = 1'b0;
    fn_err = ral.metadata_dt_config.fnum_check_en.get_mirrored_value() == 1 &&
             !(num inside {16'd0, 16'd1}) && num != 16'(last_fnum[v] + 16'd1);
    if (fn_err) emit(23, $sformatf("frame number %0d after %0d", num, last_fnum[v]));
    last_fnum[v] = num;
    // Capture Tracker: the frame still open is closed as a sync close.
    if (c_active[v]) begin
      sync_close = 1'b1;
      ctx_close(v);
      sync_close = 1'b0;
    end
    line_cnt[v]   = 0;
    w_mm[v]       = 1'b0;
    f_fnum[v]     = fn_err;
    last_bytes[v] = '0;
    last_dt[v]    = '0;
    if (dma != null) begin
      dma_window();
      dma.fs(v);
    end
    exp_w[v]    = 16'(ral.expected_resolution.expected_width.get_mirrored_value());
    exp_h[v]    = 16'(ral.expected_resolution.expected_height.get_mirrored_value());
    if (tap.active_sel === 1'b1)
      `uvm_error("CTRL_MODEL", "sensor Frame Start with the Test Pattern Generator selected")
    c_tpg[v] = 1'b0;
    cap_fs(v, lead, 1'b1, lead_vc());
  endfunction

  // Capture Tracker at a Frame Start of channel v, the lead channel lv, with dual_vc.
  local function void cap_fs(bit v, bit lead, bit dual, bit lv);
    if (lead) begin
      bit busy = cap_busy();
      int k    = -1;
      for (int s = 0; s < 2; s++) if (s_open[s]) s_wait[s] = 1'b0;
      for (int s = 1; s >= 0; s--) if (!s_open[s]) k = s;
      if (k < 0) begin
        c_orphan[v] = 1'b1;
        if (dma != null) dma.bind_none(v);
      end
      else begin
        fid_cnt     = (fid_cnt == 14'h3FFF) ? 14'd1 : 14'(fid_cnt + 14'd1);
        s_open[k]   = 1'b1;
        s_wait[k]   = dual;
        s_drop[k]   = 1'b0;
        s_fid[k]    = fid_cnt;
        s_last      = k[0];
        c_orphan[v] = 1'b0;
        c_slot[v]   = k[0];
        s_ddrop[k]  = (dma != null) && dma.cap_start(k, fid_cnt, v);
        if (st == ST_SKIP) begin
          st         = ST_RUN;
          discard[v] = 1'b0;
        end
        if (dma != null && dma.dma_run()) begin
          cov_kind   = 1'b1;
          cov_follow = follow();
          cov_ddrop  = s_ddrop[k];
          cg_drop.sample();
        end
        // Control FSM follows the drop of the DMA: the capture is marked dropped on the lead
        // channel and its Long frame is skipped on the stream, with no abort beat.
        if (s_ddrop[k] && st == ST_RUN && follow()) begin
          csi2rx_stream_abort a = csi2rx_stream_abort::type_id::create("skip");
          s_drop[k] = 1'b1;
          a.tid     = 2'd0;
          a.skip    = 1'b1;
          a.cause   = "DMA drop followed";
          skip_ap.write(a);
        end
      end
      c_active[v] = 1'b1;
      if (busy || k >= 0) end_slots();
    end
    else begin
      if (s_open[s_last] && s_wait[s_last]) begin
        s_wait[s_last] = 1'b0;
        c_orphan[v]    = 1'b0;
        c_slot[v]      = s_last;
      end
      else c_orphan[v] = 1'b1;
      if (dma != null) dma.bind_lag(v, c_orphan[v], s_last);
      c_active[v] = 1'b1;
      if (!discard[lv]) discard[v] = 1'b0;
      end_slots();
    end
  endfunction

  // Frame events of the Test Pattern Generator, and changes of active_sel.
  local task watch_tpg();
    bit sel_q;
    forever begin
      @(posedge tap.clk);
      if (tap.sys_resetn !== 1'b1) begin
        sel_q = 1'b0;
        continue;
      end
      if (tap.active_sel !== sel_q) begin
        tpg_window("active_sel change");
        for (int s = 0; s < 2; s++) if (s_open[s]) s_wait[s] = 1'b0;
        end_slots();
        sel_q = (tap.active_sel === 1'b1);
      end
      if (tap.active_sel !== 1'b1 || tap.tpg_fvc[1] !== 1'b0 || soft_rst) continue;
      if (tap.tpg_fs === 1'b1) begin
        bit v = tap.tpg_fvc[0];
        tpg_window("Test Pattern Generator Frame Start");
        if (dma != null && dma.dma_run())
          `uvm_fatal("CTRL_MODEL", "DMA path of the Test Pattern Generator: not modelled")
        if (c_active[v]) begin
          sync_close = 1'b1;
          ctx_close(v);
          sync_close = 1'b0;
        end
        c_tpg[v] = 1'b1;
        cap_fs(v, v == 1'b0, ral.tpg_control.tpg_dual_vc_en.get_mirrored_value() == 1, 1'b0);
      end
      if (tap.tpg_fe === 1'b1 && c_active[tap.tpg_fvc[0]]) begin
        tpg_window("Test Pattern Generator Frame End");
        ctx_close(tap.tpg_fvc[0]);
      end
    end
  endtask

  local function void tpg_window(string what);
    cur_lo   = $realtime - 100.0;
    cur_hi   = $realtime + lat_ns;
    cur_what = what;
  endfunction

  local function void frame_end(bit v);
    if (!f_open[v]) begin
      frame_sync_err(v, "Frame End with no frame open");
      return;
    end
    if (f_err[v]) emit(v ? 2 : 0, "Frame End of a frame with an error");
    f_open[v] = 1'b0;
    if (c_active[v]) ctx_close(v);
  endfunction

  // Close of the frame of channel v in Frame Context & Metadata Capture.
  local function void ctx_close(bit v);
    bit dropped = !c_orphan[v] && s_drop[c_slot[v]];
    c_active[v] = 1'b0;
    if (!c_tpg[v] && !sync_close && !c_orphan[v] && !dropped &&
        (w_mm[v] || line_cnt[v] != exp_h[v]))
      emit(20, $sformatf("frame of %0d lines", line_cnt[v]));
    if (!c_orphan[v] && !c_tpg[v] && dma != null) begin
      csi2rx_rec_t r;
      r.vc         = {1'b0, v};
      r.fid        = s_fid[c_slot[v]];
      r.aborted    = dropped;
      r.fnum_err   = f_fnum[v];
      r.w_mm       = w_mm[v];
      r.h_mm       = (16'(line_cnt[v]) != exp_h[v]);
      r.line_count = 16'(line_cnt[v]);
      r.byte_count = last_bytes[v];
      r.dt         = last_dt[v];
      dma_window();
      dma.record(v, r);
    end
    end_slots();
  endfunction

  local function void end_slots();
    for (int k = 0; k < 2; k++)
      if (s_open[k] && !s_wait[k] && !slot_active(k)) end_slot(k);
  endfunction

  local function bit slot_active(int k);
    for (int v = 0; v < 2; v++)
      if (c_active[v] && !c_orphan[v] && c_slot[v] == k[0]) return 1'b1;
    return 1'b0;
  endfunction

  local function void end_slot(int k);
    s_open[k] = 1'b0;
    n_ended++;
    emit(CSI2RX_EV_CAPTURE, $sformatf("capture %0d", s_fid[k]));
    if (s_drop[k] || s_ddrop[k]) begin
      n_dropped++;
      emit(14, $sformatf("capture %0d dropped%s", s_fid[k], s_drop[k] ? "" : " on the DMA path"));
    end
    if (!s_drop[k]) emit(15, $sformatf("capture %0d", s_fid[k]));
    if (dma != null) begin
      dma_window();
      dma.cap_end(k, s_drop[k]);
    end
  endfunction

  local function bit cap_busy();
    return s_open[0] || s_open[1];
  endfunction

  local function bit lead_vc();
    return ral.protocol_config.vc_exposure_map.get_mirrored_value() == 1;
  endfunction

  local function logic [3:0] lane_mask();
    return 4'((1 << lanes) - 1);
  endfunction

  // ------------------------------------------------------------------------------------------
  // Control FSM
  // ------------------------------------------------------------------------------------------

  local function void drop_cause(logic [1:0] mask, cause_e cause);
    cov_kind  = 1'b0;
    cov_cause = cause;
    cov_recov = (st != ST_RUN);
    cg_drop.sample();
    if (st != ST_RUN) return;
    // capture_drop marks the slot of each channel, or the newest open slot.
    for (int v = 0; v < 2; v++) begin
      if (!c_orphan[v] && s_open[c_slot[v]]) s_drop[c_slot[v]] = 1'b1;
      else if (s_open[s_last]) s_drop[s_last] = 1'b1;
      else if (s_open[!s_last]) s_drop[!s_last] = 1'b1;
    end
    // A mid-line cause always goes through ST_HOLD and ST_FLUSH; a packet-class cause only with
    // a capture open.
    if (cap_busy() || cause inside {CAUSE_LINE_BUFFER, CAUSE_FMTBRIDGE}) flush_captures(cur_what);
    discard = '{default: 1'b1};
    st      = ST_SKIP;
  endfunction

  local function void flush_captures(string cause);
    if (dma != null) begin
      dma_window();
      dma.abort_req(cause, cause == "core_enable cleared");
    end
    for (int k = 0; k < 2; k++) begin
      csi2rx_stream_abort a = csi2rx_stream_abort::type_id::create("abort");
      a.tid   = 2'(k);
      a.cause = cause;
      abort_ap.write(a);
    end
  endfunction

  local function bit follow();
    return ral.stream_config.stream_follow_dma_drop.get_mirrored_value() == 1;
  endfunction

  // Rise of linebuffer_full on the sensor path and fb_overflow, taken from the core.
  local task watch_buffers();
    bit full_q;
    forever begin
      bit full;
      @(posedge tap.clk);
      if (tap.sys_resetn !== 1'b1) begin
        full_q = 1'b0;
        continue;
      end
      full = (tap.linebuffer_full === 1'b1) && (tap.active_sel !== 1'b1);
      if (full && !full_q) buffer_cause(12, "Line Buffer full", lbfull_ok, CAUSE_LINE_BUFFER);
      if (tap.fb_overflow === 1'b1)
        buffer_cause(22, "Format Bridge overflow", fbovf_ok, CAUSE_FMTBRIDGE);
      full_q = full;
    end
  endtask

  local function void buffer_cause(int unsigned id, string what, bit ok, cause_e cause);
    if (!ok) begin
      `uvm_error("CTRL_MODEL", {what, " while the test does not allow it"})
      return;
    end
    cur_lo   = $realtime - 100.0;
    cur_hi   = $realtime + lat_ns;
    cur_what = what;
    if (soft_rst || gate_near()) emit(id, what, 1'b1);
    else emit(id, what);
    if (core_en && !soft_rst) drop_cause(2'b11, cause);
  endfunction

  local function void dma_window();
    dma.set_window(cur_lo, cur_hi, cur_what);
  endfunction

  // ------------------------------------------------------------------------------------------
  // Error Capture Unit
  // ------------------------------------------------------------------------------------------

  local function logic [13:0] cur_fid(bit v);
    return c_orphan[v] ? 14'd0 : s_fid[c_slot[v]];
  endfunction

  // Capture Tracker: follows cur_frame_id of both channels.
  local function void ecu_cap();
    logic [13:0] f [2];
    bit          chg [2];
    for (int v = 0; v < 2; v++) begin
      f[v]   = cur_fid(v);
      chg[v] = (f[v] != fid_q[v]) && (f[v] != 0) && (f[v] != newest);
    end
    if (chg[0] || chg[1]) begin
      prev     = newest;
      arm_prev = arm_new;
      newest   = chg[0] ? f[0] : f[1];
      arm_new  = 1'b1;
    end
    fid_q = f;
  endfunction

  // One trigger with a known channel v, or with no channel.
  local function void ecu_trigger(bit known, bit v);
    logic [13:0] fid  = known ? cur_fid(v) : newest;
    logic [15:0] line = known ? 16'(line_cnt[v]) : 16'hFFFF;
    logic [31:0] val  = {known ? {1'b0, v} : 2'b11, fid, line};
    if (gate_near()) ecap_unknown = 1'b1;
    if (fid == 0) return;
    if (arm_new && fid == newest) begin
      arm_new  = 1'b0;
      arm_prev = 1'b0;
    end
    else if (known && arm_prev && fid == prev) arm_prev = 1'b0;
    else return;
    if (val != ecap) begin
      ecap = val;
      if (!ecap_unknown) emit(CSI2RX_EV_ECAP, "error recorded", 1'b0, val);
    end
  endfunction

  // The Reset Gate may have blocked an event of the current burst.
  local function bit gate_near();
    return t_gate + tail_ns + 100.0 >= cur_lo;
  endfunction

  // ------------------------------------------------------------------------------------------

  local function void emit(int unsigned id, string what, bit may = 1'b0, logic [31:0] value = '0,
                           bit multi = 1'b0);
    csi2rx_evt e;
    if (fault_id >= 0 && id == 32'(fault_id)) begin
      fault_id = -1;
      return;
    end
    e       = csi2rx_evt::type_id::create("evt");
    e.id    = id;
    e.t_lo  = cur_lo;
    e.t_hi  = cur_hi;
    e.may   = may;
    e.multi = multi;
    e.value = value;
    e.what  = (cur_what == "") ? what : {what, ": ", cur_what};
    `uvm_info("CTRL_MODEL", e.convert2string(), UVM_HIGH)
    evt_ap.write(e);
  endfunction

  // 1 while a burst that has started is not yet applied.
  function bit in_burst();
    return burst_q.size() != 0 && burst_q[0].t_start <= $realtime;
  endfunction

  // soft_reset also clears ERROR_CAPTURE.
  function bit ecap_known();
    return !ecap_unknown;
  endfunction

endclass
