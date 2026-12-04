// File        : axi4_burst.svh
// Description : One write burst: the address channel, its data beats with strobes and WLAST, and
//               the response, with the times of the address, of the last beat and of the
//               response handshakes. n_out is the number of bursts whose address had been taken
//               and whose response had not, this one included, when its address was taken.

class axi4_burst extends uvm_object;

  `uvm_object_utils(axi4_burst)

  logic [AXI4_ID_W-1:0]   id;
  logic [AXI4_ADDR_W-1:0] addr;
  logic [7:0]             len;
  logic [2:0]             size;
  logic [1:0]             burst;
  logic                   lock;
  logic [3:0]             cache;
  logic [2:0]             prot;
  logic [3:0]             qos;
  logic [AXI4_DATA_W-1:0] data [$];
  logic [AXI4_STRB_W-1:0] strb [$];
  logic                   last [$];
  logic [1:0]             resp;
  realtime                t_aw;
  realtime                t_w;
  realtime                t_b;
  int unsigned            n_out;

  function new(string name = "axi4_burst");
    super.new(name);
  endfunction

  function int unsigned beats();
    return int'(len) + 1;
  endfunction

  // Address of beat i of an INCR burst, aligned to the size after the first beat.
  function longint unsigned beat_addr(int unsigned i);
    longint unsigned n = longint'(1) << size;
    longint unsigned a = longint'(addr);
    return (i == 0) ? a : ((a / n) * n + longint'(i) * n);
  endfunction

  function string convert2string();
    return $sformatf({"id %0d addr 0x%08h len %0d size %0d burst %b cache %b prot %b qos %0d ",
                      "resp %b"}, id, addr, len, size, burst, cache, prot, qos, resp);
  endfunction

endclass
