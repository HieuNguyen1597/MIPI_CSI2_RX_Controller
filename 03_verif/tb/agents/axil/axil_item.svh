// File        : axil_item.svh
// Description : One AXI4-Lite access.
//               AXIL_WRITE       addr, data, strb, prot; resp is BRESP
//               AXIL_READ        addr, prot; data and resp are RDATA and RRESP
//               AXIL_WRITE_READ  the write above and a read of rd_addr, all valid in the same
//                                cycle; rd_data and rd_resp return the read
//               The delays are in lite_aclk cycles: aw_delay, w_delay and ar_delay before each
//               VALID, b_delay and r_delay before each READY. The monitor publishes only
//               AXIL_WRITE and AXIL_READ items, with concurrent set on a read whose ARVALID rose
//               while a write was in progress, t_req the time the address (and for a write the
//               data) had been accepted, and for a write b_wait, the lite_aclk cycles from that
//               time to BVALID.

class axil_item extends uvm_sequence_item;

  rand axil_kind_e  kind;
  rand logic [11:0] addr;
  rand logic [31:0] data;
  rand logic [3:0]  strb;
  rand logic [2:0]  prot;
  rand logic [11:0] rd_addr;
  rand logic [2:0]  rd_prot;
  rand int unsigned aw_delay;
  rand int unsigned w_delay;
  rand int unsigned ar_delay;
  rand int unsigned b_delay;
  rand int unsigned r_delay;

  logic [1:0]       resp;
  logic [31:0]      rd_data;
  logic [1:0]       rd_resp;
  bit               concurrent;
  bit               aborted;   // cut short by lite_aresetn
  realtime          t_req;
  int unsigned      b_wait;

  constraint c_delay {
    aw_delay <= 8; w_delay <= 8; ar_delay <= 8; b_delay <= 8; r_delay <= 8;
    soft aw_delay dist {0 := 4, [1:3] := 2, [4:8] := 1};
    soft w_delay  dist {0 := 4, [1:3] := 2, [4:8] := 1};
    soft ar_delay dist {0 := 4, [1:3] := 2, [4:8] := 1};
    soft b_delay  dist {0 := 4, [1:3] := 2, [4:8] := 1};
    soft r_delay  dist {0 := 4, [1:3] := 2, [4:8] := 1};
  }
  constraint c_strb { soft strb == 4'hF; }

  `uvm_object_utils_begin(axil_item)
    `uvm_field_enum(axil_kind_e, kind, UVM_DEFAULT)
    `uvm_field_int(addr, UVM_DEFAULT)
    `uvm_field_int(data, UVM_DEFAULT)
    `uvm_field_int(strb, UVM_DEFAULT)
    `uvm_field_int(prot, UVM_DEFAULT)
    `uvm_field_int(resp, UVM_DEFAULT)
  `uvm_object_utils_end

  function new(string name = "axil_item");
    super.new(name);
    strb = 4'hF;
    prot = 3'b000;
  endfunction

  function string convert2string();
    string s;
    case (kind)
      AXIL_WRITE: s = $sformatf("write 0x%03h = 0x%08h strb %b prot %b resp %b", addr, data, strb,
                                prot, resp);
      AXIL_READ:  s = $sformatf("read 0x%03h = 0x%08h prot %b resp %b%s", addr, data, prot, resp,
                                concurrent ? " (during a write)" : "");
      default:    s = $sformatf("write 0x%03h = 0x%08h strb %b resp %b, read 0x%03h = 0x%08h %b",
                                addr, data, strb, resp, rd_addr, rd_data, rd_resp);
    endcase
    return aborted ? {s, " (aborted)"} : s;
  endfunction

endclass
