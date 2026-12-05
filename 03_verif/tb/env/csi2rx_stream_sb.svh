// File        : csi2rx_stream_sb.svh
// Description : stream_sb: compares each line received on the AXI4-Stream output with the
//               next line the reference model expects on the stream, in order: TID, start of
//               frame on the first image line of a frame only, TUSER[1] on TLAST equal to
//               err_wc_align, and the pixels, recovered from the bytes of the line with the
//               format of its frame. An abort beat must match an abort expected on its TID within
//               abort_window_ns, in either order.
//               Abort of a frame in flight: at an abort request every line still expected becomes
//               optional. The optional lines received must come whole and in order; the line
//               closed by an abort beat must be the start of the next expected line; the first
//               abort beat then removes every optional line left. An abort beat that comes
//               before its request is seen removes the lines still expected when the request is
//               seen.
//               A capture whose lead Frame Start comes after an abort request, and before its
//               last abort beat, can be discarded whole by the frame gate while the abort is
//               still in progress: its lines are skipped when a line of a later capture arrives
//               first, and are not required at the end of the test.
//               Errors: a line or an abort beat that is not expected, and an expected line or
//               abort beat not received by the end of the test. wait_drained() lets a test wait
//               until every expected line and abort beat has been received; discard_expected()
//               drops the lines still expected, at a soft_reset while the ISP holds TREADY low.
//               cg_out is sampled on each line and abort beat received.

`uvm_analysis_imp_decl(_exp)
`uvm_analysis_imp_decl(_obs)
`uvm_analysis_imp_decl(_abort)

class csi2rx_stream_sb extends uvm_component;

  `uvm_component_utils(csi2rx_stream_sb)

  uvm_analysis_imp_exp #(csi2rx_pix_line, csi2rx_stream_sb)       exp_export;
  uvm_analysis_imp_obs #(axis_line, csi2rx_stream_sb)             obs_export;
  uvm_analysis_imp_abort #(csi2rx_stream_abort, csi2rx_stream_sb) abort_export;
  realtime                                                        abort_window_ns = 2000.0;
  axis_sink                                                       sink;
  // Self-check: the next fault lines are compared with bit 0 of their first expected pixel
  // inverted.
  int unsigned                                                    fault;

  local csi2rx_pix_line exp_q [$];
  local realtime        abort_exp_t [2][$];
  local string          abort_exp_c [2][$];
  local realtime        abort_obs_t [2][$];
  local bit             cut_seen;
  local realtime        t_cut;
  local realtime        t_abort;      // last abort beat received
  local int unsigned    passed_cap;   // capture of the last line received
  local int unsigned    n_lines, n_frames, n_px, n_err, n_abort, n_cut, n_skip, n_part;

  // cg_out sample values
  local int unsigned cov_kind;        // 0 line, 1 abort beat
  local bit          cov_s16, cov_d16;
  local int unsigned cov_mode;
  local int unsigned cov_stall;
  local int unsigned cov_cause;
  local bit          cov_part;

  covergroup cg_out;
    option.per_instance = 1;
    cp_stream_format: coverpoint cov_s16 iff (cov_kind == 0);
    cp_dma_format: coverpoint cov_d16 iff (cov_kind == 0);
    cx_format: cross cp_stream_format, cp_dma_format;
    cp_tready: coverpoint cov_mode iff (cov_kind == 0) {
      bins on     = {AXIS_READY_ON};
      bins random = {AXIS_READY_RANDOM};
      bins burst  = {AXIS_READY_BURST};
      bins toggle = {AXIS_READY_TOGGLE};
    }
    cp_stall: coverpoint cov_stall iff (cov_kind == 0) {
      bins none   = {0};
      bins one    = {1};
      bins short  = {[2:15]};
      bins mid    = {[16:255]};
      bins long   = {[256:$]};
    }
    cp_abort_cause: coverpoint cov_cause iff (cov_kind == 1) {
      bins axis_enable = {0};
      bins core_enable = {1};
      bins packet      = {2};
      bins line_buffer = {3};
      bins fmtbridge   = {4};
    }
    cp_abort_line: coverpoint cov_part iff (cov_kind == 1) {
      bins no_bytes   = {0};
      bins line_bytes = {1};
    }
  endgroup

  function new(string name, uvm_component parent);
    super.new(name, parent);
    cg_out = new();
  endfunction

  function void build_phase(uvm_phase phase);
    super.build_phase(phase);
    exp_export   = new("exp_export", this);
    obs_export   = new("obs_export", this);
    abort_export = new("abort_export", this);
  endfunction

  // Abort request: one call per TID, TID 0 first.
  function void write_abort(csi2rx_stream_abort t);
    bit k = t.tid[0];
    if (t.skip) return;
    if (k == 1'b0) n_cut++;
    cut_seen = 1'b1;
    t_cut    = $realtime;
    if (abort_obs_t[k].size() != 0) begin
      // The abort beat came first: nothing still expected is sent.
      abort_match(k, abort_obs_t[k].pop_front());
      sample_cause(t.cause, 1'b0);
      exp_q.delete();
      return;
    end
    foreach (exp_q[i]) exp_q[i].opt = 1'b1;
    abort_exp_t[k].push_back($realtime);
    abort_exp_c[k].push_back(t.cause);
  endfunction

  local function void abort_match(bit tid, realtime t_other);
    realtime d = $realtime - t_other;
    if (d > abort_window_ns)
      fail($sformatf("abort beat on TID %0d and its cause %0.1f ns apart", tid, d));
  endfunction

  function void write_exp(csi2rx_pix_line t);
    if (t.stream_on) exp_q.push_back(t);
  endfunction

  function void write_obs(axis_line t);
    if (t.abort) abort_beat(t);
    else line(t);
  endfunction

  local function void abort_beat(axis_line t);
    bit k = t.tid[0];
    n_abort++;
    t_abort = $realtime;
    if (t.tid[1]) begin
      fail($sformatf("abort beat not expected: %s", t.convert2string()));
      return;
    end
    if (t.bytes.size() != 0) begin
      n_part++;
      if (exp_q.size() == 0) fail($sformatf("abort beat closes a line not expected: %s",
                                            t.convert2string()));
      else part_line(t, exp_q.pop_front());
    end
    for (int i = exp_q.size() - 1; i >= 0; i--)
      if (exp_q[i].opt) exp_q.delete(i);
    if (abort_exp_t[k].size() != 0) begin
      abort_match(k, abort_exp_t[k].pop_front());
      sample_cause(abort_exp_c[k].pop_front(), t.bytes.size() != 0);
    end
    else abort_obs_t[k].push_back($realtime);
  endfunction

  // A line cut by an abort beat: the bytes received start the expected line.
  local function void part_line(axis_line t, csi2rx_pix_line e);
    csi2_byte_q_t b = csi2rx_line_bytes(e.px, e.raw10(), e.stream_raw16);
    int           bad = -1;
    if (t.tid != e.tid || t.sof != e.sof)
      fail($sformatf("%s: cut with TID %0d, start of frame %b, expected %0d, %b",
                     e.convert2string(), t.tid, t.sof, e.tid, e.sof));
    if (t.bytes.size() >= b.size())
      fail($sformatf("%s: abort beat after %0d bytes of a line of %0d", e.convert2string(),
                     t.bytes.size(), b.size()));
    else
      foreach (t.bytes[i])
        if (bad < 0 && t.bytes[i] !== b[i]) bad = i;
    if (bad >= 0)
      fail($sformatf("%s: byte %0d of the cut line is %02h, expected %02h", e.convert2string(),
                     bad, t.bytes[bad], b[bad]));
    passed_cap = e.cap;
  endfunction

  local function void line(axis_line t);
    csi2rx_pix_line e;
    csi2rx_px_q_t   px;
    string          fmt;
    int unsigned    n_bad = 0;
    int             first = -1;
    // Skip the captures the frame gate may have discarded.
    while (exp_q.size() != 0 && !same(t, exp_q[0]) && may_skip(exp_q[0])) begin
      int unsigned c = exp_q[0].cap;
      n_skip++;
      `uvm_info("STREAM_SB", $sformatf("capture %0d not sent while an abort was in progress", c),
                UVM_MEDIUM)
      for (int i = exp_q.size() - 1; i >= 0; i--)
        if (exp_q[i].cap == c) exp_q.delete(i);
    end
    if (exp_q.size() == 0) begin
      fail($sformatf("line not expected: %s", t.convert2string()));
      return;
    end
    e   = exp_q.pop_front();
    if (fault != 0 && e.px.size() != 0) begin
      fault--;
      e.px[0] ^= 16'h0001;
    end
    fmt = e.stream_raw16 ? "RAW16" : (e.raw10() ? "RAW10" : "RAW12");
    passed_cap = e.cap;
    if (t.tid != e.tid || t.sof != e.sof || t.err != e.err)
      fail($sformatf("%s: received TID %0d, start of frame %b, TUSER[1] %b, expected %0d, %b, %b",
                     e.convert2string(), t.tid, t.sof, t.err, e.tid, e.sof, e.err));
    if (!csi2rx_bytes_to_px(t.bytes, e.raw10(), e.stream_raw16, px) || px.size() != e.px.size())
      fail($sformatf("%s: %0d bytes received, expected %0d (%0d pixels in %s)",
                     e.convert2string(), t.bytes.size(),
                     csi2rx_line_bytes(e.px, e.raw10(), e.stream_raw16).size(), e.px.size(), fmt));
    else begin
      foreach (px[i])
        if (px[i] !== e.px[i]) begin
          if (first < 0) first = i;
          n_bad++;
        end
      if (n_bad != 0)
        fail($sformatf("%s: %0d pixels differ in %s, first pixel %0d is %03h, expected %03h",
                       e.convert2string(), n_bad, fmt, first, px[first], e.px[first]));
    end
    n_lines++;
    n_px += e.px.size();
    if (e.sof) n_frames++;
    cov_kind  = 0;
    cov_s16   = e.stream_raw16;
    cov_d16   = e.dma_raw16;
    cov_mode  = (sink != null) ? int'(sink.mode) : 0;
    cov_stall = t.max_stall;
    cg_out.sample();
    `uvm_info("STREAM_SB", $sformatf("%s %s: %s", e.convert2string(), fmt, t.convert2string()),
              UVM_HIGH)
  endfunction

  local function bit same(axis_line t, csi2rx_pix_line e);
    csi2_byte_q_t b;
    if (t.tid != e.tid || t.sof != e.sof) return 1'b0;
    b = csi2rx_line_bytes(e.px, e.raw10(), e.stream_raw16);
    return t.bytes == b;
  endfunction

  // The capture of e started after the last abort request and before its last abort beat.
  local function bit may_skip(csi2rx_pix_line e);
    bit pending = abort_exp_t[0].size() != 0 || abort_exp_t[1].size() != 0;
    return cut_seen && e.cap != passed_cap && !e.opt && e.t_cap >= t_cut &&
           (pending || e.t_cap <= t_abort);
  endfunction

  local function void sample_cause(string c, bit part);
    cov_kind = 1;
    cov_part = part;
    case (c)
      "axis_enable cleared": cov_cause = 0;
      "core_enable cleared": cov_cause = 1;
      "Line Buffer full":    cov_cause = 3;
      "Format Bridge overflow": cov_cause = 4;
      default:               cov_cause = 2;
    endcase
    cg_out.sample();
  endfunction

  local function int unsigned n_required();
    int unsigned n = 0;
    foreach (exp_q[i]) if (!may_skip(exp_q[i])) n++;
    return n;
  endfunction

  // soft_reset with no beat taken since the lines were sent: every line still expected is
  // discarded with the stream FIFO.
  function void discard_expected();
    exp_q.delete();
  endfunction

  // Returns once no expected line is left, or after timeout_ns, and then idle_ns more so that a
  // line that follows is still seen.
  task wait_drained(realtime timeout_ns = 100_000.0, realtime idle_ns = 1000.0);
    realtime t_end = $realtime + timeout_ns;
    while ((n_required() != 0 || abort_exp_t[0].size() != 0 || abort_exp_t[1].size() != 0) &&
           $realtime < t_end)
      #(100.0);
    #(idle_ns);
  endtask

  local function void fail(string msg);
    n_err++;
    `uvm_error("STREAM_SB", msg)
  endfunction

  function void check_phase(uvm_phase phase);
    int unsigned n = n_required();
    if (n != 0)
      foreach (exp_q[i])
        if (!may_skip(exp_q[i])) begin
          fail($sformatf("%0d expected lines not received, the first is %s", n,
                         exp_q[i].convert2string()));
          break;
        end
    for (int k = 0; k < 2; k++) begin
      if (abort_exp_t[k].size() != 0)
        fail($sformatf("%0d abort beats expected on TID %0d not received", abort_exp_t[k].size(),
                       k));
      if (abort_obs_t[k].size() != 0)
        fail($sformatf("%0d abort beats on TID %0d not expected, the first at %0.1f ns",
                       abort_obs_t[k].size(), k, abort_obs_t[k][0]));
    end
  endfunction

  function void report_phase(uvm_phase phase);
    string s = $sformatf({"%0d lines in %0d frames, %0d pixels, %0d abort beats (%0d closing a ",
                          "line), %0d abort requests, %0d captures not sent, %0d errors"},
                         n_lines, n_frames, n_px, n_abort, n_part, n_cut, n_skip, n_err);
    `uvm_info("STREAM_SB", s, UVM_LOW)
  endfunction

endclass
