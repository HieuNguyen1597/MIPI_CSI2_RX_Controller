// File        : axis_item.svh
// Description : axis_beat is one transfer (TVALID and TREADY high). axis_line is one line as the
//               ISP sees it: the bytes kept by TKEEP up to TLAST, TID, TUSER[0] of the first beat
//               and TUSER[1] of the last. An abort beat (TKEEP 0 with TLAST) gives a line with
//               abort set, holding the bytes received before it. stall is the number of cycles
//               a beat waited for TREADY, max_stall the longest wait in a line.

class axis_beat extends uvm_sequence_item;

  `uvm_object_utils(axis_beat)

  logic [15:0] data;
  logic [1:0]  keep;
  logic        last;
  logic [1:0]  user;
  logic [1:0]  tid;
  int unsigned stall;

  function new(string name = "axis_beat");
    super.new(name);
  endfunction

  function string convert2string();
    return $sformatf("TID %0d TKEEP %b TLAST %b TUSER %b TDATA %04h", tid, keep, last, user, data);
  endfunction

endclass

class axis_line extends uvm_object;

  `uvm_object_utils(axis_line)

  logic [1:0]   tid;
  bit           sof;
  bit           err;
  bit           abort;
  axis_byte_q_t bytes;
  int unsigned  n_beats;
  int unsigned  max_stall;
  realtime      t_end;

  function new(string name = "axis_line");
    super.new(name);
  endfunction

  function string convert2string();
    string s = $sformatf("TID %0d, %0d bytes in %0d beats", tid, bytes.size(), n_beats);
    if (sof)   s = {s, ", TUSER[0]"};
    if (err)   s = {s, ", TUSER[1]"};
    if (abort) s = {s, ", abort"};
    return s;
  endfunction

endclass
