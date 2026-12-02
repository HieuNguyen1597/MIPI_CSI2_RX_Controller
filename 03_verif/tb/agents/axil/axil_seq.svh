// File        : axil_seq.svh
// Description : axil_access_seq runs one access with the fields set by the caller and copies the
//               response back. With rand_delays = 1 the delays are drawn at random (0 to 3
//               cycles each); otherwise the given ones are used.

class axil_access_seq extends uvm_sequence #(axil_item);

  `uvm_object_utils(axil_access_seq)

  axil_kind_e  kind       = AXIL_READ;
  logic [11:0] addr;
  logic [31:0] data;
  logic [3:0]  strb       = 4'hF;
  logic [2:0]  prot       = 3'b000;
  logic [11:0] rd_addr;
  logic [2:0]  rd_prot    = 3'b000;
  int unsigned aw_delay, w_delay, ar_delay, b_delay, r_delay;
  bit          rand_delays = 1'b0;

  logic [1:0]  resp;
  logic [31:0] rd_data;
  logic [1:0]  rd_resp;

  function new(string name = "axil_access_seq");
    super.new(name);
  endfunction

  task body();
    req = axil_item::type_id::create("req");
    start_item(req);
    req.kind    = kind;
    req.addr    = addr;
    req.data    = data;
    req.strb    = strb;
    req.prot    = prot;
    req.rd_addr = rd_addr;
    req.rd_prot = rd_prot;
    if (rand_delays) begin
      req.aw_delay = $urandom_range(3);
      req.w_delay  = $urandom_range(3);
      req.ar_delay = $urandom_range(3);
      req.b_delay  = $urandom_range(3);
      req.r_delay  = $urandom_range(3);
    end
    else begin
      req.aw_delay = aw_delay;
      req.w_delay  = w_delay;
      req.ar_delay = ar_delay;
      req.b_delay  = b_delay;
      req.r_delay  = r_delay;
    end
    finish_item(req);
    resp    = req.resp;
    rd_data = req.rd_data;
    rd_resp = req.rd_resp;
    if (kind == AXIL_READ) data = req.data;
  endtask

endclass
