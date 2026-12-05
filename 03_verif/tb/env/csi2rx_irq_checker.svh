// File        : csi2rx_irq_checker.svh
// Description : irq_checker: Interrupt & Error Aggregator against csi2rx_ctrl_model, at the
//               signals between Blocks No. 11 and No. 14, sampled on sys_clk.
//               - csi2_irq in each cycle equals !soft_reset && global_enable && |(IRQ_STATUS &
//                 IRQ_ENABLE) of the cycle before;
//               - a flag falls only after its clear strobe, soft_reset, resetn or full_reset;
//                 each bit written with 1 to IRQ_STATUS gets one clear strobe, before or after
//                 the write response, and no strobe comes without such a write;
//               - every rise of a flag, step of a counter and new ERROR_CAPTURE matches a
//                 predicted event whose window holds it, and every predicted event is seen, unless
//                 the Reset Gate was closed during its window, the flag was already set, or the
//                 counter is at its maximum. stop_state is predicted here from cl_stopstate.
//               - the write response of an IRQ_STATUS write with bits set comes 2 to
//                 IRQ_CLR_TIMEOUT + 3 lite_aclk cycles after the address and data, that of any
//                 other write after 2 cycles.
//               The changes of each value are kept for a while, so that reg_sb can compare a read
//               with the values the core held when it was read. cg_irq is sampled here.

`uvm_analysis_imp_decl(_evt)

typedef enum int unsigned {
  TAP_IRQ, TAP_ECC, TAP_CRC, TAP_DROP, TAP_LABORT, TAP_PACKET, TAP_ECAP, TAP_FCOUNT, TAP_TS,
  TAP_GSP, TAP_STICKY, TAP_DMA_STATUS, TAP_OWNERSHIP, TAP_FRAME_ID, TAP_BUF_ERR, TAP_AXI_TRACE,
  TAP_AXI_ADDR, TAP_AXI_COUNT, TAP_N
} csi2rx_tap_e;

class csi2rx_irq_checker extends uvm_component;

  `uvm_component_utils(csi2rx_irq_checker)

  uvm_analysis_imp_evt #(csi2rx_evt, csi2rx_irq_checker)  evt_export;
  uvm_analysis_imp_axil #(axil_item, csi2rx_irq_checker) axil_export;
  virtual csi2rx_tap_if tap;
  virtual irq_if        irq;
  virtual ppi_if        ppi;
  virtual clk_rst_if    crst;
  csi2rx_dut_cfg        dut;
  csi2rx_ctrl_model     model;
  csi2rx_reg_block      ral;
  realtime              sys_ns      = 4.0;        // sys_clk period
  realtime              obs_wait_ns = 40_000.0;   // a change waits this long for its event
  realtime              keep_ns     = 100_000.0;  // history kept for reg_sb
  realtime              strobe_ns   = 1000.0;     // a clear strobe and its write this close

  // Pops of the generic short packet FIFO.
  int unsigned          n_pops;
  realtime              t_pop;

  typedef struct {
    int unsigned id;
    bit          cnt;     // counter step, else flag rise or new ERROR_CAPTURE
    logic [31:0] value;
    realtime     t;
  } obs_t;

  typedef struct {
    realtime     t;
    logic [63:0] v;
  } hist_t;

  typedef logic [31:0] vals_t [TAP_N];

  local csi2rx_evt   pred_q [$];
  local obs_t        obs_q [$];
  local hist_t       hist [TAP_N][$];
  local realtime     blk_lo [$], blk_hi [$];     // Reset Gate closed
  local bit          blk_on;
  local int unsigned tail;
  local realtime     t_high [24];
  // A clear strobe and its IRQ_STATUS write are matched in either order: the strobe comes
  // before the write response when the clear is held in ST_BWAIT, and after it otherwise.
  local logic [23:0] strobe_free;                 // strobes with no write yet
  local realtime     t_free [24];
  local logic [23:0] clr_pend;                    // bits written with 1 with no strobe yet
  local realtime     t_pend [24];
  local realtime     t_lite_cut = -1.0e9;         // lite_aresetn fell: a write may be cut
  local int unsigned n_err, n_pred, n_matched, n_irq_cyc;
  local realtime     t_preset = -1.0e9;
  local int unsigned preset_q;

  // cg_irq sample values
  local int unsigned cov_bit;
  local bit          cov_en;
  local bit          cov_kept;     // a clear held in ST_BWAIT until its timeout
  local int unsigned cov_sat;
  local logic [1:0]  cov_vc;
  local int unsigned cov_gated;

  covergroup cg_irq_flag;
    option.per_instance = 1;
    cp_bit: coverpoint cov_bit { bins b[] = {[0:23]}; }
    cp_en:  coverpoint cov_en;
    x_bit_en: cross cp_bit, cp_en;
  endgroup

  covergroup cg_irq_misc with function sample(int unsigned kind);
    option.per_instance = 1;
    cp_clear: coverpoint cov_kept iff (kind == 0) { bins cleared = {0}; bins set_again = {1}; }
    cp_sat:   coverpoint cov_sat iff (kind == 1) { bins c[] = {4, 5, 6, 14, 19}; }
    cp_ecap:  coverpoint cov_vc iff (kind == 2) { bins vc0 = {0}; bins vc1 = {1}; bins none = {3}; }
    cp_gated: coverpoint cov_gated iff (kind == 3) { bins blocked = {[0:CSI2RX_EV_PACKET]}; }
  endgroup

  function new(string name, uvm_component parent);
    super.new(name, parent);
    cg_irq_flag = new();
    cg_irq_misc = new();
  endfunction

  function void build_phase(uvm_phase phase);
    super.build_phase(phase);
    evt_export  = new("evt_export", this);
    axil_export = new("axil_export", this);
  endfunction

  // ------------------------------------------------------------------------------------------
  // Predictions and writes
  // ------------------------------------------------------------------------------------------

  function void write_evt(csi2rx_evt e);
    n_pred++;
    pred_q.push_back(e);
    // Changes already seen, in order.
    for (int i = 0; i < obs_q.size(); ) begin
      if (!match(e, obs_q[i])) i++;
      else begin
        obs_q.delete(i);
        if (seen(e) && !e.multi) break;
      end
    end
  endfunction

  // IRQ_STATUS writes: a clear strobe for each bit written with 1, and the write response time.
  function void write_axil(axil_item t);
    logic [31:0] m;
    logic [23:0] clr;
    if (t.kind != AXIL_WRITE || t.resp !== AXIL_OKAY || t.addr[11:2] != 10'h11) begin
      if (t.kind == AXIL_WRITE && t.resp === AXIL_OKAY && t.b_wait != 2)
        fail($sformatf("%s: write response after %0d cycles, expected 2", t.convert2string(),
                       t.b_wait));
      return;
    end
    for (int i = 0; i < 4; i++) m[8 * i +: 8] = {8{t.strb[i]}};
    clr = 24'(t.data & m);
    for (int b = 0; b < 24; b++)
      if (clr[b] && strobe_free[b]) strobe_free[b] = 1'b0;
      else if (clr[b]) begin
        clr_pend[b] = 1'b1;
        t_pend[b]   = $realtime;
      end
    if (clr == '0) begin
      if (t.b_wait != 2)
        fail($sformatf("%s: write response after %0d cycles, expected 2", t.convert2string(),
                       t.b_wait));
    end
    else begin
      if (t.b_wait < 2 || t.b_wait > dut.irq_clr_timeout + 3)
        fail($sformatf("%s: write response after %0d cycles, expected 2 to %0d",
                       t.convert2string(), t.b_wait, dut.irq_clr_timeout + 3));
      cov_kept = (t.b_wait >= dut.irq_clr_timeout + 2);
      cg_irq_misc.sample(0);
      `uvm_info("IRQ_CHK", $sformatf("%s: write response after %0d cycles", t.convert2string(),
                                     t.b_wait), UVM_MEDIUM)
    end
  endfunction

  local function void strobes();
    for (int b = 0; b < 24; b++)
      if (tap.irq_clear_strobe[b] === 1'b1) begin
        if (clr_pend[b]) clr_pend[b] = 1'b0;
        else begin
          strobe_free[b] = 1'b1;
          t_free[b]      = $realtime;
        end
      end
    for (int b = 0; b < 24; b++) begin
      if (strobe_free[b] && $realtime - t_free[b] > strobe_ns) begin
        strobe_free[b] = 1'b0;
        if (t_free[b] - t_lite_cut > strobe_ns)
          fail($sformatf("clear strobe of IRQ_STATUS.%s at %0.3f us, bit not written",
                         CSI2RX_IRQ_NAME[b], t_free[b] / 1000.0));
      end
      if (clr_pend[b] && $realtime - t_pend[b] > strobe_ns) begin
        clr_pend[b] = 1'b0;
        fail($sformatf("no clear strobe for IRQ_STATUS.%s written at %0.3f us",
                       CSI2RX_IRQ_NAME[b], t_pend[b] / 1000.0));
      end
    end
  endfunction

  // ------------------------------------------------------------------------------------------
  // Sampling
  // ------------------------------------------------------------------------------------------

  task run_phase(uvm_phase phase);
    logic [23:0] st_q, en_q, clr_q;
    logic        ge_q, sr_q, stop_q;
    vals_t       cnt_q;
    bit          rst_q = 1'b1;
    fork
      forever begin
        @(negedge crst.lite_aresetn);
        t_lite_cut = $realtime;
      end
    join_none
    forever begin
      @(posedge tap.clk);
      if (tap.sys_resetn !== 1'b1) begin
        pred_q.delete();
        obs_q.delete();
        strobe_free = '0;
        clr_pend    = '0;
        tail        = 0;
        rst_q       = 1'b1;
        stop_q      = 1'b0;
        record_all();
        continue;
      end
      // A preset in progress, or served since the last sample.
      if (tap.preset_n != tap.preset_done || tap.preset_n != preset_q) t_preset = $realtime;
      preset_q = tap.preset_n;
      if (!rst_q) begin
        check_irq(st_q, en_q, ge_q, sr_q);
        flags(st_q, clr_q, sr_q);
        counters(cnt_q, sr_q);
      end
      gate();
      if (ppi.cl_stopstate === 1'b1 && stop_q === 1'b0) stop_event();
      stop_q = ppi.cl_stopstate;
      strobes();
      if (tap.gsp_pop === 1'b1) begin
        n_pops++;
        t_pop = $realtime;
      end
      st_q  = tap.irq_status;
      en_q  = tap.irq_enable_mask;
      clr_q = tap.irq_clear_strobe;
      ge_q  = tap.global_irq_enable;
      sr_q  = tap.soft_reset;
      cnt_q = values();
      rst_q = 1'b0;
      record_all();
      expire();
    end
  endtask

  local function void check_irq(logic [23:0] st, logic [23:0] en, logic ge, logic sr);
    logic exp = !sr && ge && ((st & en) != '0);
    if (irq.irq !== exp) begin
      fail($sformatf("csi2_irq %b, expected %b: IRQ_STATUS %06h, IRQ_ENABLE %06h, global %b",
                     irq.irq, exp, st, en, ge));
    end
    if (exp) n_irq_cyc++;
  endfunction

  local function void flags(logic [23:0] st_q, logic [23:0] clr_q, logic sr_q);
    logic [23:0] st = tap.irq_status;
    for (int b = 0; b < 24; b++) begin
      if (st[b] === 1'b1) t_high[b] = $realtime;
      if (st[b] === 1'b1 && st_q[b] === 1'b0) begin
        cov_bit = b;
        cov_en  = tap.global_irq_enable && tap.irq_enable_mask[b];
        cg_irq_flag.sample();
        observe(b, 1'b0, '0);
      end
      if (st[b] === 1'b0 && st_q[b] === 1'b1 && !clr_q[b] && !sr_q)
        fail($sformatf("IRQ_STATUS.%s cleared with no clear strobe", CSI2RX_IRQ_NAME[b]));
    end
  endfunction

  // Counter steps; a reset to 0 and a preset are not steps.
  local function void counters(vals_t q, logic sr_q);
    vals_t v = values();
    if (!sr_q && v[TAP_ECC][15:0] == 16'(q[TAP_ECC][15:0] + 16'd1)) observe(5, 1'b1, '0);
    if (!sr_q && v[TAP_ECC][31:16] == 16'(q[TAP_ECC][31:16] + 16'd1)) observe(6, 1'b1, '0);
    step(v[TAP_CRC], q[TAP_CRC], 4, sr_q);
    step(v[TAP_DROP], q[TAP_DROP], 14, sr_q);
    step(v[TAP_LABORT], q[TAP_LABORT], 19, sr_q);
    step(v[TAP_PACKET], q[TAP_PACKET], CSI2RX_EV_PACKET, sr_q);
    step(v[TAP_FCOUNT], q[TAP_FCOUNT], CSI2RX_EV_CAPTURE, sr_q);
    if (v[TAP_ECAP] != q[TAP_ECAP] && !(sr_q && v[TAP_ECAP] == '0)) begin
      cov_vc = v[TAP_ECAP][31:30];
      cg_irq_misc.sample(2);
      observe(CSI2RX_EV_ECAP, 1'b0, v[TAP_ECAP]);
    end
  endfunction

  local function void step(logic [31:0] v, logic [31:0] q, int unsigned id, logic sr_q);
    if (v == q || (sr_q && v == '0) || $realtime - t_preset < 100.0) return;
    if (v == q + 32'd1) observe(id, 1'b1, '0);
    else fail($sformatf("%s count changed from %0d to %0d", csi2rx_ev_name(id), q, v));
  endfunction

  local function vals_t values();
    vals_t v;
    v[TAP_IRQ]    = 32'(tap.irq_status);
    v[TAP_ECC]    = tap.ecc_err_cnt;
    v[TAP_CRC]    = tap.crc_err_cnt;
    v[TAP_DROP]   = tap.frame_drop_cnt;
    v[TAP_LABORT] = 32'(tap.lane_abort_cnt);
    v[TAP_PACKET] = tap.packet_cnt;
    v[TAP_ECAP]   = tap.error_capture;
    v[TAP_FCOUNT] = tap.frame_count;
    v[TAP_TS]     = tap.timestamp[31:0];
    v[TAP_GSP]    = 32'(tap.gsp_data);
    v[TAP_STICKY] = {28'd0, tap.meta_overflow, tap.dma_ovf_sticky, tap.sp_fifo_ovf_sticky,
                     tap.linebuf_ovf_sticky};
    v[TAP_DMA_STATUS] = {30'd0, tap.active_buffer, tap.dma_busy};
    v[TAP_OWNERSHIP]  = {28'd0, tap.buf1_state, tap.buf0_state};
    v[TAP_FRAME_ID]   = {2'd0, tap.frame_id_buf1, 2'd0, tap.frame_id_buf0};
    v[TAP_BUF_ERR]    = {tap.buf1_last_valid_line, tap.buf0_last_valid_line};
    v[TAP_AXI_TRACE]  = {22'd0, tap.axi_fault_resp, tap.axi_fault_awid};
    v[TAP_AXI_ADDR]   = tap.axi_fault_awaddr;
    v[TAP_AXI_COUNT]  = {tap.bresp_decerr_count, tap.bresp_slverr_count};
    return v;
  endfunction

  // Reset Gate of MAS 6.13, from the gate sources of the core.
  local function void gate();
    bit src = (tap.soft_reset !== 1'b0) || (tap.phy_rst_in_progress !== 1'b0);
    bit blk = src || tail != 0;
    tail = src ? dut.rst_tail : ((tail != 0) ? tail - 1 : 0);
    if (blk && !blk_on) begin
      blk_lo.push_back($realtime);
      blk_hi.push_back($realtime);
    end
    if (blk) blk_hi[blk_hi.size() - 1] = $realtime;
    blk_on = blk;
  endfunction

  local function bit gated(realtime lo, realtime hi);
    foreach (blk_lo[i])
      if (blk_lo[i] <= hi + 10.0 && blk_hi[i] + 10.0 >= lo) return 1'b1;
    return 1'b0;
  endfunction

  // The rising edge of cl_stopstate reaches the flag within SYNC_STAGES + 2 cycles.
  local function void stop_event();
    csi2rx_evt e = csi2rx_evt::type_id::create("evt");
    e.id   = 11;
    e.t_lo = $realtime;
    e.t_hi = $realtime + (dut.sync_stages + 4) * sys_ns;
    e.what = "cl_stopstate rose";
    write_evt(e);
  endfunction

  // ------------------------------------------------------------------------------------------
  // Matching
  // ------------------------------------------------------------------------------------------

  local function void observe(int unsigned id, bit cnt, logic [31:0] value);
    obs_t o;
    o.id    = id;
    o.cnt   = cnt;
    o.value = value;
    o.t     = $realtime;
    foreach (pred_q[i])
      if (match(pred_q[i], o)) return;
    obs_q.push_back(o);
  endfunction

  local function bit match(csi2rx_evt e, obs_t o);
    if (e.id != o.id || o.t < e.t_lo || o.t > e.t_hi) return 1'b0;
    if (o.cnt) begin
      if (e.cnt_seen) return 1'b0;
      e.cnt_seen = 1'b1;
    end
    else begin
      if (e.flag_seen && !e.multi) return 1'b0;
      if (e.id == CSI2RX_EV_ECAP && e.value != o.value) return 1'b0;
      e.flag_seen = 1'b1;
    end
    n_matched++;
    return 1'b1;
  endfunction

  local function bit seen(csi2rx_evt e);
    return (e.flag_seen || e.id >= 24) && (e.cnt_seen || !e.has_counter() ||
                                          e.id == CSI2RX_EV_ECAP);
  endfunction

  local function void expire();
    realtime now = $realtime;
    for (int i = pred_q.size() - 1; i >= 0; i--) begin
      csi2rx_evt e = pred_q[i];
      if (e.t_hi > now) continue;
      pred_q.delete(i);
      if (e.may) continue;
      if (gated(e.t_lo, e.t_hi)) begin
        cov_gated = e.id;
        if (e.id <= CSI2RX_EV_PACKET) cg_irq_misc.sample(3);
        continue;
      end
      if (e.has_counter() && !e.cnt_seen) begin
        if (at_max(e.id)) begin
          cov_sat = e.id;
          cg_irq_misc.sample(1);
        end
        else fail({"event not counted: ", e.convert2string()});
      end
      if (e.id < 24 && !e.flag_seen && t_high[e.id] < e.t_lo)
        fail({"flag not set: ", e.convert2string()});
      if (e.id == CSI2RX_EV_ECAP && !e.flag_seen && model.ecap_known())
        fail({"ERROR_CAPTURE not updated: ", e.convert2string()});
    end
    for (int i = obs_q.size() - 1; i >= 0; i--) begin
      if (obs_q[i].t + obs_wait_ns > now) continue;
      if (!(obs_q[i].id == CSI2RX_EV_ECAP && !model.ecap_known()))
        fail($sformatf("%s %s at %0.3f us with no event%s", csi2rx_ev_name(obs_q[i].id),
                       obs_q[i].cnt ? "count advanced" : "set", obs_q[i].t / 1000.0,
                       (obs_q[i].id == CSI2RX_EV_ECAP) ?
                         $sformatf(": 0x%08h", obs_q[i].value) : ""));
      obs_q.delete(i);
    end
    while (blk_hi.size() > 1 && blk_hi[0] < now - keep_ns) begin
      void'(blk_lo.pop_front());
      void'(blk_hi.pop_front());
    end
  endfunction

  local function bit at_max(int unsigned id);
    case (id)
      5:  return tap.ecc_err_cnt[15:0] == 16'hFFFF;
      6:  return tap.ecc_err_cnt[31:16] == 16'hFFFF;
      4:  return tap.crc_err_cnt == 32'hFFFF_FFFF;
      14: return tap.frame_drop_cnt == 32'hFFFF_FFFF;
      19: return tap.lane_abort_cnt == 16'hFFFF;
      default: return 1'b0;
    endcase
  endfunction

  // ------------------------------------------------------------------------------------------
  // History for reg_sb
  // ------------------------------------------------------------------------------------------

  local function void record_all();
    vals_t v = values();
    for (int k = 0; k < int'(TAP_N); k++) begin
      logic [63:0] x = (k == int'(TAP_TS)) ? tap.timestamp : 64'(v[k]);
      int unsigned n = hist[k].size();
      if (n == 0 || hist[k][n - 1].v !== x) begin
        hist_t h;
        h.t = $realtime;
        h.v = x;
        hist[k].push_back(h);
      end
      while (hist[k].size() > 2 && hist[k][1].t < $realtime - keep_ns) void'(hist[k].pop_front());
    end
  endfunction

  // 1 if the value v, compared under mask, was held at some time from t0 to t1.
  function bit held(csi2rx_tap_e k, logic [63:0] v, logic [63:0] mask, realtime t0, realtime t1);
    for (int i = 0; i < hist[k].size(); i++) begin
      realtime t_next = (i + 1 < hist[k].size()) ? hist[k][i + 1].t : $realtime + 1.0;
      if (t_next <= t0 || hist[k][i].t > t1) continue;
      if (((hist[k][i].v ^ v) & mask) == '0) return 1'b1;
    end
    return 1'b0;
  endfunction

  // Full value of k whose bits under mask equal v, held from t0 to t1.
  function logic [63:0] held_value(csi2rx_tap_e k, logic [63:0] v, logic [63:0] mask, realtime t0,
                                   realtime t1);
    for (int i = hist[k].size() - 1; i >= 0; i--) begin
      realtime t_next = (i + 1 < hist[k].size()) ? hist[k][i + 1].t : $realtime + 1.0;
      if (t_next <= t0 || hist[k][i].t > t1) continue;
      if (((hist[k][i].v ^ v) & mask) == '0) return hist[k][i].v;
    end
    return '0;
  endfunction

  // ------------------------------------------------------------------------------------------

  local function void fail(string msg);
    n_err++;
    `uvm_error("IRQ_CHK", msg)
  endfunction

  // A flag with no counter that was high during the window of its event.
  local function bit already_set(csi2rx_evt e);
    return e.id < 24 && !e.has_counter() && t_high[e.id] >= e.t_lo;
  endfunction

  function void check_phase(uvm_phase phase);
    foreach (pred_q[i])
      if (!pred_q[i].may && !seen(pred_q[i]) && !gated(pred_q[i].t_lo, $realtime) &&
          !already_set(pred_q[i]))
        fail({"event not seen by the end of the test: ", pred_q[i].convert2string()});
    foreach (obs_q[i])
      fail($sformatf("%s at %0.3f us with no event", csi2rx_ev_name(obs_q[i].id),
                     obs_q[i].t / 1000.0));
  endfunction

  function void report_phase(uvm_phase phase);
    `uvm_info("IRQ_CHK", $sformatf({"%0d events predicted, %0d changes matched, csi2_irq high ",
                                    "%0d cycles, %0d errors"}, n_pred, n_matched, n_irq_cyc,
                                   n_err), UVM_LOW)
  endfunction

endclass
