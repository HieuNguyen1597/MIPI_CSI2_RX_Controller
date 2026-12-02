// File        : axis_line_builder.svh
// Description : Collects the 16-bit beats of a line up to TLAST and publishes it as an axis_line.
//               Rules of the 16-bit output checked here:
//               - TKEEP is 11 on every beat before TLAST, and 11 or 01 on the TLAST beat (a line
//                 with an odd number of bytes ends on one byte); a beat with TKEEP 00 is an abort
//                 beat and must carry TLAST, TUSER 10 and TDATA 0;
//               - TUSER[0] only on the first beat of a line, TUSER[1] only with TLAST;
//               - TID does not change inside a line;
//               - no X or Z in a byte kept by TKEEP or in the control fields.
//               A line still open at the end of the test is an error.

class axis_line_builder extends uvm_subscriber #(axis_beat);

  `uvm_component_utils(axis_line_builder)

  uvm_analysis_port #(axis_line) ap;

  local axis_line    cur;
  local int unsigned n_lines, n_aborts, n_err;

  function new(string name, uvm_component parent);
    super.new(name, parent);
  endfunction

  function void build_phase(uvm_phase phase);
    super.build_phase(phase);
    ap = new("ap", this);
  endfunction

  function void write(axis_beat t);
    if ($isunknown({t.keep, t.last, t.user, t.tid})) begin
      fail($sformatf("control field unknown: %s", t.convert2string()));
      return;
    end
    if (t.keep == 2'b00) begin
      abort_beat(t);
      return;
    end
    if (cur == null) begin
      cur     = axis_line::type_id::create("line");
      cur.tid = t.tid;
      cur.sof = t.user[0];
    end
    else begin
      if (t.user[0]) fail($sformatf("TUSER[0] after the first beat of a line: %s",
                                    t.convert2string()));
      if (t.tid != cur.tid) fail($sformatf("TID %0d inside a line of TID %0d", t.tid, cur.tid));
    end
    if (!t.last && t.keep != 2'b11)
      fail($sformatf("TKEEP %b before TLAST", t.keep));
    if (t.last && t.keep == 2'b10)
      fail($sformatf("TKEEP %b on the TLAST beat does not start at byte 0", t.keep));
    if (t.user[1] && !t.last)
      fail($sformatf("TUSER[1] without TLAST: %s", t.convert2string()));
    for (int k = 0; k < 2; k++)
      if (t.keep[k]) begin
        if ($isunknown(t.data[8 * k +: 8]))
          fail($sformatf("byte %0d unknown: %s", k, t.convert2string()));
        cur.bytes.push_back(t.data[8 * k +: 8]);
      end
    cur.n_beats++;
    if (t.stall > cur.max_stall) cur.max_stall = t.stall;
    if (t.last) begin
      cur.err = t.user[1];
      close();
    end
  endfunction

  // Closes the open line, if any; on its own it is a line of no bytes.
  local function void abort_beat(axis_beat t);
    if (!t.last || t.user !== 2'b10 || t.data !== 16'd0)
      fail($sformatf("beat with TKEEP 00 is not an abort beat: %s", t.convert2string()));
    if (cur == null) begin
      cur     = axis_line::type_id::create("line");
      cur.tid = t.tid;
    end
    else if (t.tid != cur.tid)
      fail($sformatf("abort beat on TID %0d inside a line of TID %0d", t.tid, cur.tid));
    cur.abort = 1'b1;
    cur.err   = 1'b1;
    cur.n_beats++;
    if (t.stall > cur.max_stall) cur.max_stall = t.stall;
    n_aborts++;
    close();
  endfunction

  local function void close();
    cur.t_end = $realtime;
    n_lines++;
    `uvm_info("AXIS_LINE", cur.convert2string(), UVM_HIGH)
    ap.write(cur);
    cur = null;
  endfunction

  local function void fail(string msg);
    n_err++;
    `uvm_error("AXIS_LINE", msg)
  endfunction

  function void check_phase(uvm_phase phase);
    if (cur != null)
      fail($sformatf("line without TLAST at the end of the test: %s", cur.convert2string()));
  endfunction

  function void report_phase(uvm_phase phase);
    `uvm_info("AXIS_LINE", $sformatf("%0d lines, %0d abort beats, %0d errors", n_lines, n_aborts,
                                     n_err), UVM_LOW)
  endfunction

endclass
