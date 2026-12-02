// File        : csi2rx_dma_model.svh
// Description : Model of the DMA path (MAS 6.15, 9.3) at the level of captures, frames and lines.
//               csi2rx_ctrl_model calls it at each event of Frame Context & Metadata Capture and
//               Control FSM it applies: Frame Start, capture start and end, the binding of the
//               lag channel, image and embedded lines that reach the pixel path, the record of a
//               channel at its close, the abort request of a drop, and soft_reset. The register
//               writes it takes from the monitor.
//               - Frame Binder: at a capture start, a free buffer is claimed, alternating
//                 between the two when both are free, while dma_enable and dma_start are set and
//                 dma_abort is clear; with no free buffer the capture is dropped on the DMA path
//                 (dma_drop). Each channel is bound at its Frame Start to the buffer of its
//                 capture, or to discard.
//               - Buffer FSM: a buffer completes when its capture has ended and every channel
//                 that joined it has its record and as many lines as the record counts; it is
//                 then released as SW_OWNED_VALID. It is aborted by a drop, dma_abort, dma_enable
//                 cleared, a line longer than bytes_per_line, a write past its region, a line
//                 count that differs from the record, or a write response SLVERR or DECERR, also
//                 once all its data is written (ST_DRAIN); it then becomes SW_OWNED_ERROR when
//                 err_frame_policy was 1 at the claim and returns to free otherwise. soft_reset
//                 returns every buffer being written to free. BUFFER_RELEASE frees a buffer
//                 owned by software.
//               - Content: line i of channel x at base + x * DMA_BUFFER_SIZE + i * stride, in the
//                 format of dma_format (csi2rx_line_bytes); the record of each channel from
//                 offset 0x00 of its metadata area and the embedded payload from 0x80, words of
//                 one frame contiguous (MAS 6.11).
//               - Write responses, from axi_checker in the order of the bus: each SLVERR or
//                 DECERR sets axi_write_error and advances its count of AXI_ERROR_COUNT up to
//                 0xFFFF; the first one since the last soft_reset is held as AXI_FAULT_TRACE and
//                 AXI_FAULT_ADDR. bufN_last_valid_line of a buffer aborted by a write error is
//                 the last line written with OKAY before its first error. The lines of the
//                 aborted frame that arrive afterwards may still be written from the queues of
//                 the DMA, so they are kept for mem_sb without being counted.
//               Predictions: the claims with FRAME_ID, dma_drop, the changes of BUFFER_OWNERSHIP,
//               and the events of IRQ_STATUS bits 13, 16, 17 and 18 for irq_checker. The claims,
//               dma_drop and BUFFER_OWNERSHIP of the core, sampled on sys_clk, must match them;
//               a buffer whose ownership changes to software is handed to mem_sb, which compares
//               the memory with the expected bytes. The time a buffer takes to drain its writes
//               depends on the memory, so a release to software is expected within done_ns of
//               the event that completes or aborts it, and a buffer aborted back to free is not
//               claimed again within drain_ns.

`uvm_analysis_imp_decl(_dma_axil)

class csi2rx_dma_model extends uvm_component;

  `uvm_component_utils(csi2rx_dma_model)

  uvm_analysis_imp_dma_axil #(axil_item, csi2rx_dma_model) axil_export;
  uvm_analysis_port #(csi2rx_evt)                          evt_ap;
  csi2rx_reg_block                                         ral;
  csi2rx_dut_cfg                                           dut;
  virtual csi2rx_tap_if                                    tap;
  csi2rx_mem_sb                                            mem_sb;
  realtime                                                 done_ns  = 20_000.0;
  realtime                                                 lat_ns   = 2000.0;
  realtime                                                 drain_ns = 5000.0;
  realtime                                                 obs_wait_ns = 5000.0;
  // Timestamp ns per ns of simulation: TS_INCR / 2^24 ns per sys_clk period (MAS 6.11).
  real                                                     ts_scale = 1.0;
  // Embedded payload of the frames starting while it is set may be lost upstream
  // (meta_overflow): its bytes and err_summary.meta_overflow are not predicted.
  bit                                                      loss_may;
  // Self-check: the next fault RAW lines are expected with bit 0 of their first byte inverted.
  int unsigned                                             fault;

  typedef struct {
    int unsigned   kind;      // 0 ownership, 1 claim, 2 dma_drop
    int unsigned   b;
    logic [1:0]    v;         // ownership, or frame_id of a claim in fid
    logic [13:0]   fid;
    realtime       lo, hi;
    csi2rx_dma_cap cap;
    string         what;
  } exp_t;

  // A claim, dma_drop or ownership change of the core, waiting for its prediction.
  typedef struct {
    int unsigned   kind;
    int unsigned   b;
    logic [1:0]    v;
    logic [13:0]   fid;
    logic [15:0]   lvl;
    realtime       t;
  } obs_t;

  csi2rx_dma_st_e    st [2];
  csi2rx_dma_cap     cap [2];
  int unsigned       n_claims, n_drops, n_valid, n_error, n_free, n_aborted, n_resp_err;
  int unsigned       n_drain_err;     // write errors after the buffer was complete
  // AXI_ERROR_COUNT, AXI_FAULT_TRACE and AXI_FAULT_ADDR as predicted
  logic [15:0]       slverr_cnt, decerr_cnt;
  logic [31:0]       fault_trace, fault_addr;
  bit                fault_held;

  local bit          last_buf;
  local bit          en_q, abort_q;
  local bit          pend_ok [2];
  local bit          pend_buf [2];
  local bit          act_ok [2];
  local bit          act_buf [2];
  local bit          slot_ok [2];
  local bit          slot_buf [2];
  local bit          raw16 [2];
  local int unsigned emb_words [2];
  local int unsigned emb_lines [2];
  local logic [31:0] ext_val [2][2];
  local bit          lost [2];        // embedded payload of the current frame may be lost
  local realtime     t_free [2];      // a buffer left by the DMA is free again by then
  local csi2rx_dma_cap tail [2];      // aborted by a write error during the frame of a channel
  local csi2rx_evt   last_evt;
  local realtime     t_ts0;           // release of the reset of the sys_clk domain
  local realtime     cur_lo, cur_hi;
  local string       cur_what;
  local exp_t        exp_q [$];
  local obs_t        obs_q [$];
  local axil_item    wr_q [$];
  local event        reg_written;
  local int unsigned n_err;

  // cg_dma sample values
  local int unsigned cov_trans;
  local int unsigned cov_cause;
  local bit          cov_policy;
  local int unsigned cov_beats;
  local bit          cov_split;
  local int unsigned cov_out;
  local bit          cov_meta;
  local logic [1:0]  cov_resp;
  local int unsigned cov_lat;

  covergroup cg_dma with function sample(int unsigned kind);
    option.per_instance = 1;
    cp_trans: coverpoint cov_trans iff (kind == 0) {
      bins claim = {0}; bins valid = {1}; bins error = {2}; bins free = {3};
      bins release_valid = {4}; bins release_error = {5}; bins drop = {6};
      bins release_ignored = {7};
    }
    cp_cause: coverpoint cov_cause iff (kind == 1) {
      bins drop = {0}; bins core_disable = {1}; bins dma_abort = {2}; bins dma_enable = {3};
      bins line_long = {4}; bins raw_region = {5}; bins meta_region = {6}; bins soft_reset = {7};
      bins write_error = {9};
    }
    cp_policy: coverpoint cov_policy iff (kind == 1);
    x_cause_policy: cross cp_cause, cp_policy {
      ignore_bins sr = binsof(cp_cause.soft_reset);
    }
    cp_beats: coverpoint cov_beats iff (kind == 2) {
      bins one = {1}; bins few = {[2:15]}; bins many = {[16:255]}; bins max = {256};
    }
    cp_split: coverpoint cov_split iff (kind == 2 && !cov_meta) { bins at_4k = {1}; }
    cp_out: coverpoint cov_out iff (kind == 2) {
      bins one = {1}; bins some = {[2:7]}; bins max = {[8:$]};
    }
    cp_stream: coverpoint cov_meta iff (kind == 2);
    cp_resp: coverpoint cov_resp iff (kind == 2) {
      bins okay = {0}; bins slverr = {2}; bins decerr = {3};
    }
    x_stream_resp: cross cp_stream, cp_resp;
    cp_lat: coverpoint cov_lat iff (kind == 2) {
      bins quick = {[0:5]}; bins middle = {[6:20]}; bins slow = {[21:$]};
    }
  endgroup

  function new(string name, uvm_component parent);
    super.new(name, parent);
    cg_dma = new();
  endfunction

  function void build_phase(uvm_phase phase);
    super.build_phase(phase);
    axil_export = new("axil_export", this);
    evt_ap      = new("evt_ap", this);
  endfunction

  function void start_of_simulation_phase(uvm_phase phase);
    reset_all();
  endfunction

  function void write_dma_axil(axil_item t);
    if (t.kind == AXIL_WRITE && t.resp === AXIL_OKAY) begin
      wr_q.push_back(t);
      -> reg_written;
    end
  endfunction

  task run_phase(uvm_phase phase);
    fork
      forever begin
        @(reg_written);
        while (wr_q.size() != 0) reg_write(wr_q.pop_front());
      end
      // The reset level is sampled on sys_clk, so a reset asserted before run_phase or an edge
      // the simulator does not report on the tap still sets the time base.
      begin
        bit in_rst = 1'b1;
        forever begin
          @(posedge tap.clk);
          if (tap.sys_resetn !== 1'b1) begin
            if (!in_rst) reset_all();
            in_rst = 1'b1;
          end else if (in_rst) begin
            in_rst = 1'b0;
            t_ts0  = $realtime;
          end
        end
      end
      observe();
    join
  endtask

  // ------------------------------------------------------------------------------------------
  // Resets and registers
  // ------------------------------------------------------------------------------------------

  local function void reset_all();
    for (int b = 0; b < 2; b++) begin
      st[b]     = DMA_ST_FREE;
      cap[b]    = null;
      t_free[b] = 0.0;
    end
    exp_q.delete();
    obs_q.delete();
    ext_val = '{default: '0};
    soft_state();
    fault_state();
    en_q    = 1'b0;
    abort_q = 1'b0;
  endfunction

  local function void soft_state();
    last_buf  = 1'b1;
    pend_ok   = '{default: 1'b0};
    act_ok    = '{default: 1'b0};
    slot_ok   = '{default: 1'b0};
    emb_words = '{default: 0};
    emb_lines = '{default: 0};
    lost      = '{default: 1'b0};
    tail      = '{default: null};
  endfunction

  // AXI_FAULT_TRACE, AXI_FAULT_ADDR and AXI_ERROR_COUNT are cleared by soft_reset and resets.
  local function void fault_state();
    slverr_cnt  = '0;
    decerr_cnt  = '0;
    fault_trace = '0;
    fault_addr  = '0;
    fault_held  = 1'b0;
  endfunction

  // soft_reset: every buffer being written returns to free whatever err_frame_policy; buffers
  // owned by software keep their state.
  function void soft_reset();
    set_window($realtime - 200.0, $realtime + lat_ns, "soft_reset");
    for (int b = 0; b < 2; b++) begin
      if (pending(b)) warn_timing($sformatf("soft_reset while buffer %0d may still drain", b));
      if (st[b] == DMA_ST_WRITE) begin
        cov_cause  = 7;
        cov_policy = cap[b].policy;
        cg_dma.sample(1);
        cap[b].why = "soft_reset";
        leave(b, DMA_ST_FREE);
      end
    end
    soft_state();
    fault_state();
    ext_val = '{default: '0};
  endfunction

  local function void reg_write(axil_item t);
    bit en, start, abort;
    set_window($realtime - 200.0, $realtime + lat_ns, "register write");
    if (t.addr[11:2] == 10'(32'hB0 >> 2))
      for (int b = 0; b < 2; b++) if (t.strb[0] && t.data[b]) release_buf(b);
    en    = (ral.dma_control.dma_enable.get_mirrored_value() == 1);
    start = (ral.dma_control.dma_start.get_mirrored_value() == 1);
    abort = (ral.dma_control.dma_abort.get_mirrored_value() == 1);
    if (en_q && !en) abort_all("dma_enable cleared", 3);
    if (abort && !abort_q) abort_all("dma_abort", 2);
    en_q    = en;
    abort_q = abort;
  endfunction

  local function void release_buf(int b);
    if (st[b] != DMA_ST_SW_VALID && st[b] != DMA_ST_SW_ERROR) begin
      cov_trans = 7;
      cg_dma.sample(0);
      return;
    end
    cov_trans = (st[b] == DMA_ST_SW_VALID) ? 4 : 5;
    cg_dma.sample(0);
    if (pending(b))
      warn_timing($sformatf("BUFFER_RELEASE of buffer %0d before its release to software", b));
    st[b] = DMA_ST_FREE;
    t_free[b] = $realtime + lat_ns;
    expect_own(b, 2'b00, cap[b], "BUFFER_RELEASE");
    n_free++;
  endfunction

  function bit dma_run();
    return ral.dma_control.dma_enable.get_mirrored_value() == 1 &&
           ral.dma_control.dma_start.get_mirrored_value() == 1 &&
           ral.dma_control.dma_abort.get_mirrored_value() == 0;
  endfunction

  // ------------------------------------------------------------------------------------------
  // Events from csi2rx_ctrl_model
  // ------------------------------------------------------------------------------------------

  function void set_window(realtime lo, realtime hi, string what);
    cur_lo   = lo;
    cur_hi   = hi;
    cur_what = what;
  endfunction

  // A Frame Start of channel v taken by Capture Tracker, before its new binding: the previous
  // binding of the channel ends (sof_evt).
  function void fs(bit v);
    if (act_ok[v] && st[act_buf[v]] == DMA_ST_WRITE) begin
      csi2rx_dma_cap c = cap[act_buf[v]];
      c.moved[v] = 1'b1;
      line_check(c, v);
    end
    raw16[v]     = (ral.dma_control.dma_format.get_mirrored_value() == 1);
    emb_words[v] = 0;
    emb_lines[v] = 0;
    lost[v]      = loss_may;
    act_ok[v]    = 1'b0;
    tail[v]      = null;
    if (loss_may) emit(13, "embedded payload may be lost", cur_lo, cur_hi + done_ns, 1'b1);
  endfunction

  // Capture start in slot k for lead channel v. Returns 1 for dma_drop.
  function bit cap_start(int k, logic [13:0] fid, bit v);
    int pick = -1;
    pend_ok[v] = 1'b0;
    slot_ok[k] = 1'b0;
    if (!dma_run()) return 1'b0;
    if (st[!last_buf] == DMA_ST_FREE) pick = !last_buf;
    else if (st[last_buf] == DMA_ST_FREE) pick = last_buf;
    if (pick < 0) begin
      n_drops++;
      cov_trans = 6;
      cg_dma.sample(0);
      add_exp(2, 0, 2'b00, '0, cur_lo, cur_hi, null, "dma_drop");
      return 1'b1;
    end
    if (t_free[pick] > $realtime)
      warn_timing($sformatf("claim of buffer %0d while its writes may still drain", pick));
    claim(pick, fid, v);
    slot_ok[k]  = 1'b1;
    slot_buf[k] = pick[0];
    pend_ok[v]  = 1'b1;
    pend_buf[v] = pick[0];
    act_ok[v]   = 1'b1;
    act_buf[v]  = pick[0];
    return 1'b0;
  endfunction

  local function void claim(int b, logic [13:0] fid, bit v);
    csi2rx_dma_cap c = csi2rx_dma_cap::type_id::create("cap");
    logic [31:0]   a = (b == 0) ? 32'(ral.dma_buffer0_addr.get_mirrored_value())
                                : 32'(ral.dma_buffer1_addr.get_mirrored_value());
    int unsigned   pad;
    c.b         = b;
    c.n         = ++n_claims;
    c.fid       = fid;
    c.t_claim   = $realtime;
    c.base      = longint'({a[31:3], 3'b000});
    c.size      = longint'(ral.dma_buffer_size.get_mirrored_value()) / 8 * 8;
    c.msize     = longint'(ral.meta_area_size.get_mirrored_value()) / 8 * 8;
    c.bpl       = int'(ral.line_pitch.bytes_per_line.get_mirrored_value());
    pad         = int'(ral.line_pitch.line_padding.get_mirrored_value());
    c.stride    = (c.bpl + pad) / 8 * 8;
    c.mbl       = int'(ral.dma_attr.max_burst_len.get_mirrored_value());
    if (c.mbl > dut.max_burst_beats - 1) c.mbl = dut.max_burst_beats - 1;
    c.qos       = 4'(ral.dma_attr.awqos.get_mirrored_value());
    c.prot      = 3'(ral.dma_attr.awprot.get_mirrored_value());
    c.policy    = (ral.dma_control.err_frame_policy.get_mirrored_value() == 1);
    c.record_id = 32'(ral.metadata_record_id.get_mirrored_value());
    c.joined[v] = 1'b1;
    c.ts_known  = (tap.preset_n == 0);
    c.ts_lo     = (cur_lo - t_ts0) * ts_scale - 50.0;
    c.ts_hi     = (cur_hi - t_ts0) * ts_scale + 50.0;
    cap[b]      = c;
    st[b]       = DMA_ST_WRITE;
    last_buf    = b[0];
    cov_trans   = 0;
    cg_dma.sample(0);
    add_exp(1, b, 2'b00, fid, cur_lo, cur_hi, c, "claim");
    `uvm_info("DMA_MODEL", $sformatf("%s claimed at %0.3f us", c.name(), $realtime / 1000.0),
              UVM_MEDIUM)
  endfunction

  // Lag channel v joins the capture of slot k, or is an orphan.
  function void bind_lag(bit v, bit orphan, int k);
    pend_ok[v] = !orphan && slot_ok[k] && st[slot_buf[k]] == DMA_ST_WRITE;
    pend_buf[v] = slot_buf[k];
    act_ok[v]  = pend_ok[v];
    act_buf[v] = pend_buf[v];
    if (pend_ok[v]) cap[pend_buf[v]].joined[v] = 1'b1;
  endfunction

  // Lead channel v opening no capture: bound to discard.
  function void bind_none(bit v);
    pend_ok[v] = 1'b0;
    act_ok[v]  = 1'b0;
  endfunction

  // An image line of channel v reaching the pixel path.
  function void line(bit v, csi2_pkt p);
    csi2rx_dma_cap c;
    if (!act_ok[v] || st[act_buf[v]] != DMA_ST_WRITE) begin
      if (tail[v] != null) void'(put_line(tail[v], v, p));
      return;
    end
    c = cap[act_buf[v]];
    if (put_line(c, v, p)) begin
      line_check(c, v);
      check_done(c);
    end
  endfunction

  // The bytes of line p expected at the next line of channel v in c, cut at bytes_per_line and
  // at the end of the RAW region. Returns 0 when the line does not fit: a buffer being written
  // is then aborted.
  local function bit put_line(csi2rx_dma_cap c, bit v, csi2_pkt p);
    csi2rx_px_q_t  px;
    bit            err;
    csi2_byte_q_t  q;
    longint unsigned a, lim;
    int unsigned   n;
    csi2rx_unpack_line(p.payload, p.dt == CSI2_DT_RAW10, px, err);
    q   = csi2rx_line_bytes(px, p.dt == CSI2_DT_RAW10, raw16[v]);
    a   = c.raw_base(v) + longint'(c.lines[v]) * c.stride;
    lim = c.raw_base(v) + c.size;
    n   = q.size();
    if (n > c.bpl) n = c.bpl;
    if (a + n > lim) n = (a >= lim) ? 0 : int'(lim - a);
    if (n != 0) begin
      csi2rx_dma_line l = csi2rx_dma_line::type_id::create("line");
      l.addr = a;
      l.d    = new[n];
      l.w    = new[n];
      for (int unsigned i = 0; i < n; i++) l.d[i] = q[i];
      if (fault != 0) begin
        fault--;
        l.d[0] ^= 8'h01;
      end
      c.raw[v].push_back(l);
    end
    if (n < q.size()) begin
      if (cap[c.b] == c && st[c.b] == DMA_ST_WRITE)
        overflow(c, (q.size() > c.bpl) ? 4 : 5,
                 $sformatf("line %0d of %0d bytes, bytes_per_line %0d", c.lines[v], q.size(),
                           c.bpl));
      return 1'b0;
    end
    c.lines[v]++;
    return 1'b1;
  endfunction

  // An embedded line of channel v: counted for the record, and written from offset 0x80 of the
  // metadata area when the channel is bound.
  function void emb(bit v, csi2_byte_q_t pay);
    int unsigned   words = (pay.size() + 3) / 4;
    int unsigned   li    = emb_lines[v];
    csi2rx_dma_cap c;
    longint unsigned a0, lim;
    extract_emb(v, li, pay);
    emb_words[v] += words;
    emb_lines[v]++;
    if (!act_ok[v] || st[act_buf[v]] != DMA_ST_WRITE) begin
      if (tail[v] == null) return;
      c = tail[v];
    end
    else c = cap[act_buf[v]];
    a0  = c.meta_base(v) + 64'h80 + 4 * longint'(c.pay_word[v]);
    lim = c.meta_base(v) + c.msize;
    if (c == tail[v]) begin
      for (int unsigned j = 0; j < pay.size() && a0 + j < lim; j++) c.expect_byte(a0 + j, pay[j]);
      c.pay_word[v] += words;
      return;
    end
    if (lost[v]) begin
      // Words may be missing, so the later ones move down: any byte of the area may change.
      for (longint unsigned a = c.meta_base(v) + 64'h80; a < lim; a++)
        if (!c.kind.exists(a)) c.expect_byte(a, 8'h00, 2);
      return;
    end
    for (int unsigned j = 0; j < pay.size(); j++) begin
      if (a0 + j >= lim) begin
        overflow(c, 6, $sformatf("embedded payload past the metadata area of %0d bytes",
                                 c.msize));
        return;
      end
      c.expect_byte(a0 + j, pay[j]);
    end
    c.pay_word[v] += words;
  endfunction

  // Extraction slots of Embedded Data Path: on embedded line line_idx, the len bytes from
  // byte_offset (at most 4) are captured right-aligned; the value is cleared at the match, when
  // the first byte of the field arrives. A len of 0 describes no field and keeps the value.
  local function void extract_emb(bit v, int unsigned li, csi2_byte_q_t pay);
    if (ral.metadata_dt_config.emb_extract_en.get_mirrored_value() != 1) return;
    for (int s = 0; s < 2 && s < int'(dut.n_extract); s++) begin
      uvm_reg_data_t d   = (s == 0) ? ral.emb_extract_cfg0.get_mirrored_value()
                                    : ral.emb_extract_cfg1.get_mirrored_value();
      int unsigned   len = int'(d[2:0]);
      int unsigned   off = int'(d[23:8]);
      if (len == 0 || int'(d[31:24]) != li || off >= pay.size()) continue;
      if (len > 4) len = 4;
      ext_val[v][s] = '0;
      for (int unsigned i = 0; i < len && off + i < pay.size(); i++)
        ext_val[v][s][8 * i +: 8] = pay[off + i];
    end
  endfunction

  // Extracted value of slot s of channel v, as EMB_EXTRACT_VCv_VALs holds it.
  function logic [31:0] extract_val(bit v, int s);
    return ext_val[v][s];
  endfunction

  // Record of channel v at its close. It goes to the buffer being written whose frame_id is
  // that of the record.
  function void record(bit v, csi2rx_rec_t r);
    int            b = -1;
    int unsigned   nw = 7 + dut.n_extract;
    logic [31:0]   w [$];
    csi2rx_dma_cap c;
    longint unsigned a;
    for (int i = 0; i < 2; i++)
      if (b < 0 && st[i] == DMA_ST_WRITE && cap[i].fid == r.fid) b = i;
    if (b < 0) return;
    c = cap[b];
    w.push_back({11'd0, lost[v], r.h_mm, r.w_mm, r.fnum_err, r.aborted, 6'd0, r.vc, 8'h01});
    w.push_back({18'd0, r.fid});
    w.push_back('0);
    w.push_back('0);
    w.push_back(c.record_id);
    w.push_back({r.line_count, r.byte_count});
    w.push_back({2'b00, r.dt, 8'(emb_lines[v]), 16'(emb_words[v])});
    for (int s = 0; s < int'(dut.n_extract); s++) w.push_back(ext_val[v][s]);
    a = c.meta_base(v);
    if (a + 4 * nw > a + c.msize) begin
      overflow(c, 6, $sformatf("record past the metadata area of %0d bytes", c.msize));
      return;
    end
    for (int unsigned i = 0; i < nw; i++)
      for (int k = 0; k < 4; k++) begin
        byte unsigned kd = (i == 2 || i == 3) ? 1 : ((i == 0 && k == 2 && lost[v]) ? 2 : 0);
        c.expect_byte(a + 4 * i + k, w[i][8 * k +: 8], kd);
      end
    c.ts_addr[v]   = a + 8;
    c.rec_seen[v]  = 1'b1;
    c.rec_lines[v] = r.line_count;
    line_check(c, v);
    check_done(c);
  endfunction

  // Capture end of slot k.
  function void cap_end(int k, bit dropped);
    csi2rx_dma_cap c;
    if (!slot_ok[k] || st[slot_buf[k]] != DMA_ST_WRITE) return;
    c = cap[slot_buf[k]];
    c.ended = 1'b1;
    if (dropped) abort(c, 0, "capture dropped");
    else check_done(c);
  endfunction

  // dma_abort_req of Control FSM: every buffer being written is aborted.
  function void abort_req(string why, bit core_disable);
    abort_all(why, core_disable ? 1 : 0);
  endfunction

  local function void abort_all(string why, int unsigned cause);
    pend_ok = '{default: 1'b0};
    act_ok  = '{default: 1'b0};
    for (int b = 0; b < 2; b++) begin
      if (st[b] == DMA_ST_WRITE) abort(cap[b], cause, why);
      else if (pending(b))
        warn_timing($sformatf("%s while buffer %0d may still be completing", why, b));
    end
  endfunction

  // ------------------------------------------------------------------------------------------
  // Buffer FSM
  // ------------------------------------------------------------------------------------------

  local function void line_check(csi2rx_dma_cap c, bit x);
    if (!c.rec_seen[x] || st[c.b] != DMA_ST_WRITE) return;
    if (c.lines[x] > c.rec_lines[x] || (c.moved[x] && c.lines[x] < c.rec_lines[x]))
      abort(c, 8, $sformatf("%0d lines on channel %0d, line_count %0d", c.lines[x], x,
                            c.rec_lines[x]));
  endfunction

  local function void check_done(csi2rx_dma_cap c);
    if (st[c.b] != DMA_ST_WRITE || !c.ended) return;
    for (int x = 0; x < 2; x++)
      if (c.joined[x] && !(c.rec_seen[x] && c.lines[x] == c.rec_lines[x])) return;
    n_valid++;
    cov_trans = 1;
    cg_dma.sample(0);
    emit(16, {c.name(), " complete"}, cur_lo, cur_hi + done_ns);
    c.ev_done = last_evt;
    leave(c.b, DMA_ST_SW_VALID);
    expect_own(c.b, 2'b01, c, "complete", done_ns);
  endfunction

  local function void overflow(csi2rx_dma_cap c, int unsigned cause, string why);
    emit(13, {c.name(), ": ", why}, cur_lo, cur_hi);
    abort(c, cause, why);
  endfunction

  local function void abort(csi2rx_dma_cap c, int unsigned cause, string why);
    if (st[c.b] != DMA_ST_WRITE) return;
    c.why      = why;
    cov_cause  = cause;
    cov_policy = c.policy;
    if (cause <= 6 || cause == 9) cg_dma.sample(1);
    `uvm_info("DMA_MODEL", $sformatf("%s aborted: %s", c.name(), why), UVM_MEDIUM)
    n_aborted++;
    if (cause == 9)
      for (int x = 0; x < 2; x++) if (act_ok[x] && act_buf[x] == c.b) tail[x] = c;
    if (c.policy) begin
      n_error++;
      cov_trans = 2;
      cg_dma.sample(0);
      emit(17, {c.name(), " aborted: ", why}, cur_lo, cur_hi + done_ns);
      leave(c.b, DMA_ST_SW_ERROR);
      expect_own(c.b, 2'b10, c, why, done_ns);
    end
    else begin
      cov_trans = 3;
      cg_dma.sample(0);
      leave(c.b, DMA_ST_FREE);
    end
  endfunction

  // A buffer leaves ST_WRITE: every binding to it is set to discard.
  local function void leave(int b, csi2rx_dma_st_e to);
    st[b] = to;
    if (to == DMA_ST_FREE) t_free[b] = $realtime + drain_ns;
    for (int x = 0; x < 2; x++) begin
      if (pend_ok[x] && pend_buf[x] == b) pend_ok[x] = 1'b0;
      if (act_ok[x] && act_buf[x] == b) act_ok[x] = 1'b0;
    end
    for (int k = 0; k < 2; k++) if (slot_ok[k] && slot_buf[k] == b) slot_ok[k] = 1'b0;
  endfunction

  // ------------------------------------------------------------------------------------------
  // Predictions and the core
  // ------------------------------------------------------------------------------------------

  local function void emit(int unsigned id, string what, realtime lo, realtime hi,
                            bit may = 1'b0);
    csi2rx_evt e = csi2rx_evt::type_id::create("evt");
    e.id   = id;
    e.may  = may;
    e.t_lo = lo;
    e.t_hi = hi;
    e.what = what;
    last_evt = e;
    evt_ap.write(e);
  endfunction

  local function void expect_own(int b, logic [1:0] v, csi2rx_dma_cap c, string what,
                                 realtime extra = 0.0);
    add_exp(0, b, v, '0, cur_lo, cur_hi + extra, c, what);
  endfunction

  local function void add_exp(int unsigned kind, int unsigned b, logic [1:0] v, logic [13:0] fid,
                              realtime lo, realtime hi, csi2rx_dma_cap c, string what);
    exp_t e;
    e.kind = kind;
    e.b    = b;
    e.v    = v;
    e.fid  = fid;
    e.lo   = lo;
    e.hi   = hi;
    e.cap  = c;
    e.what = what;
    // A change of the core may come before the model takes the burst that causes it.
    foreach (obs_q[i])
      if (same(e, obs_q[i])) begin
        matched(e, obs_q[i]);
        obs_q.delete(i);
        return;
      end
    exp_q.push_back(e);
  endfunction

  // A release of buffer b to software still expected.
  local function bit pending(int b);
    foreach (exp_q[i])
      if (exp_q[i].kind == 0 && exp_q[i].b == b && exp_q[i].v != 2'b00) return 1'b1;
    return 1'b0;
  endfunction

  local function bit same(exp_t e, obs_t o);
    if (e.kind != o.kind || o.t < e.lo || o.t > e.hi) return 1'b0;
    if (e.kind != 2 && e.b != o.b) return 1'b0;
    return e.kind != 0 || e.v == o.v;
  endfunction

  local function void matched(exp_t e, obs_t o);
    if (e.kind == 1 && o.fid !== e.fid)
      fail($sformatf("FRAME_ID.frame_id_buf%0d %0d after the claim, expected %0d", e.b, o.fid,
                     e.fid));
    if (e.kind == 0 && o.v == 2'b01) mem_sb.final_check(e.cap, 16'hFFFF, 1'b1);
    if (e.kind == 0 && o.v == 2'b10) begin
      if (e.cap.axi_err && o.lvl !== e.cap.last_ok_line())
        fail($sformatf("%s: BUFFER_ERROR_INFO.buf%0d_last_valid_line 0x%04h, expected 0x%04h",
                       e.cap.name(), e.b, o.lvl, e.cap.last_ok_line()));
      mem_sb.final_check(e.cap, o.lvl, 1'b0);
    end
  endfunction

  local function void seen(obs_t o);
    foreach (exp_q[i])
      if (same(exp_q[i], o)) begin
        matched(exp_q[i], o);
        exp_q.delete(i);
        return;
      end
    obs_q.push_back(o);
  endfunction

  local task observe();
    logic [1:0] own_q [2];
    obs_t       claim_q [$];   // claims waiting 3 cycles for FRAME_ID
    int         wait_q [$];
    own_q = '{default: 2'b00};
    forever begin
      logic [1:0] own [2];
      obs_t       o;
      @(posedge tap.clk);
      if (tap.sys_resetn !== 1'b1) begin
        own_q = '{default: 2'b00};
        claim_q.delete();
        wait_q.delete();
        obs_q.delete();
        continue;
      end
      own[0] = tap.buf0_state;
      own[1] = tap.buf1_state;
      o.t    = $realtime;
      if (tap.dma_buf_claim === 1'b1) begin
        o.kind = 1;
        o.b    = tap.dma_buf_index;
        claim_q.push_back(o);
        wait_q.push_back(3);
      end
      for (int i = wait_q.size() - 1; i >= 0; i--)
        if (--wait_q[i] == 0) begin
          obs_t c = claim_q[i];
          c.fid = (c.b == 0) ? tap.frame_id_buf0 : tap.frame_id_buf1;
          claim_q.delete(i);
          wait_q.delete(i);
          seen(c);
        end
      if (tap.dma_drop === 1'b1) begin
        o.kind = 2;
        o.b    = 0;
        seen(o);
      end
      for (int b = 0; b < 2; b++)
        if (own[b] !== own_q[b]) begin
          o.kind = 0;
          o.b    = b;
          o.v    = own[b];
          o.lvl  = (b == 0) ? tap.buf0_last_valid_line : tap.buf1_last_valid_line;
          seen(o);
        end
      own_q = own;
      expire();
    end
  endtask

  local function string what_of(int unsigned kind, logic [1:0] v);
    case (kind)
      0:       return $sformatf("BUFFER_OWNERSHIP %b", v);
      1:       return "claim";
      default: return "dma_drop";
    endcase
  endfunction

  local function void expire();
    for (int i = exp_q.size() - 1; i >= 0; i--)
      if (exp_q[i].hi < $realtime) begin
        fail($sformatf("%s of buffer %0d (%s) not seen from %0.3f to %0.3f us",
                       what_of(exp_q[i].kind, exp_q[i].v), exp_q[i].b, exp_q[i].what,
                       exp_q[i].lo / 1000.0, exp_q[i].hi / 1000.0));
        exp_q.delete(i);
      end
    for (int i = obs_q.size() - 1; i >= 0; i--)
      if (obs_q[i].t + obs_wait_ns < $realtime) begin
        fail($sformatf("%s of buffer %0d at %0.3f us with none predicted",
                       what_of(obs_q[i].kind, obs_q[i].v), obs_q[i].b, obs_q[i].t / 1000.0));
        obs_q.delete(i);
      end
  endfunction

  // A test whose timing lets the core and the model take a different order is not checked
  // reliably; it is reported as an error of the test.
  local function void warn_timing(string msg);
    fail({"test timing: ", msg});
  endfunction

  local function void fail(string msg);
    n_err++;
    `uvm_error("DMA_MODEL", msg)
  endfunction

  // ------------------------------------------------------------------------------------------
  // Write responses
  // ------------------------------------------------------------------------------------------

  // Response of burst t, called by axi_checker in the order of the bus. A RAW burst answered
  // OKAY or EXOKAY before the first error of its capture counts for bufN_last_valid_line.
  // SLVERR or DECERR aborts the buffer, also once its data is all written (ST_DRAIN): a release
  // as SW_OWNED_VALID still expected is then replaced by the abort.
  function void bresp(axi4_burst t);
    int            b = t.id[0];
    csi2rx_dma_cap c = cap[b];
    string         what;
    if (t.resp[1] == 1'b0) begin
      if (c != null && !c.axi_err && !t.id[1]) begin
        c.ok_lo.push_back(longint'(t.addr));
        c.ok_hi.push_back(longint'(t.addr) + (longint'(t.beats()) << t.size));
      end
      return;
    end
    n_resp_err++;
    what = $sformatf("%s at 0x%08h, AWID %0d", (t.resp == 2'b10) ? "SLVERR" : "DECERR", t.addr,
                     t.id);
    if (t.resp == 2'b10 && slverr_cnt != 16'hFFFF) slverr_cnt++;
    if (t.resp == 2'b11 && decerr_cnt != 16'hFFFF) decerr_cnt++;
    if (!fault_held) begin
      fault_held  = 1'b1;
      fault_trace = {22'd0, t.resp, 8'(t.id)};
      fault_addr  = 32'(t.addr);
    end
    set_window(t.t_b - 100.0, t.t_b + lat_ns, what);
    emit(18, what, cur_lo, cur_hi);
    if (c == null || c.axi_err) return;
    c.axi_err = 1'b1;
    if (st[b] == DMA_ST_SW_VALID && cap[b] == c) begin
      foreach (exp_q[i])
        if (exp_q[i].kind == 0 && exp_q[i].b == b && exp_q[i].v == 2'b01) begin
          exp_q.delete(i);
          if (c.ev_done != null) c.ev_done.may = 1'b1;
          n_valid--;
          n_drain_err++;
          st[b] = DMA_ST_WRITE;
          break;
        end
    end
    if (st[b] == DMA_ST_WRITE && cap[b] == c) abort(c, 9, what);
  endfunction

  // Buffer the next capture start claims, as in cap_start(); -1 when none is free.
  function int next_buf();
    if (st[!last_buf] == DMA_ST_FREE) return int'(!last_buf);
    if (st[last_buf] == DMA_ST_FREE) return int'(last_buf);
    return -1;
  endfunction

  // c was aborted by a write error and lines of its frame may still be written.
  function bit in_tail(csi2rx_dma_cap c);
    return c != null && (tail[0] == c || tail[1] == c);
  endfunction

  // Called by axi_checker for every burst.
  function void cov_burst(axi4_burst b, realtime cyc_ns);
    longint unsigned bytes = longint'(b.beats()) << b.size;
    cov_beats = b.beats();
    cov_meta  = b.id[1];
    cov_split = ((longint'(b.addr) + bytes) % 4096 == 0);
    cov_out   = b.n_out;
    cov_resp  = b.resp;
    cov_lat   = int'((b.t_b - b.t_w) / cyc_ns);
    cg_dma.sample(2);
  endfunction

  function void check_phase(uvm_phase phase);
    foreach (exp_q[i])
      fail($sformatf("%s of buffer %0d (%s) not seen by the end of the test",
                     what_of(exp_q[i].kind, exp_q[i].v), exp_q[i].b, exp_q[i].what));
    foreach (obs_q[i])
      fail($sformatf("%s of buffer %0d at %0.3f us with none predicted",
                     what_of(obs_q[i].kind, obs_q[i].v), obs_q[i].b, obs_q[i].t / 1000.0));
  endfunction

  function void report_phase(uvm_phase phase);
    `uvm_info("DMA_MODEL", $sformatf({"%0d claims, %0d DMA drops, %0d buffers valid, %0d in ",
                                      "error, %0d released, %0d error responses (%0d after the ",
                                      "data was complete), %0d errors"}, n_claims, n_drops,
                                     n_valid, n_error, n_free, n_resp_err, n_drain_err, n_err),
              UVM_LOW)
  endfunction

endclass
