// File        : axil_reg_adapter.svh
// Description : Converts register model accesses to axil items and back. The read data of an item
//               is returned in the item itself.

class axil_reg_adapter extends uvm_reg_adapter;

  `uvm_object_utils(axil_reg_adapter)

  function new(string name = "axil_reg_adapter");
    super.new(name);
    supports_byte_enable = 1'b1;
    provides_responses   = 1'b0;
  endfunction

  virtual function uvm_sequence_item reg2bus(const ref uvm_reg_bus_op rw);
    axil_item it = axil_item::type_id::create("reg_item");
    it.kind = (rw.kind == UVM_WRITE) ? AXIL_WRITE : AXIL_READ;
    it.addr = rw.addr[11:0];
    it.data = rw.data[31:0];
    it.strb = (rw.kind == UVM_WRITE) ? rw.byte_en[3:0] : 4'hF;
    it.prot = 3'b000;
    {it.aw_delay, it.w_delay, it.ar_delay, it.b_delay, it.r_delay} = '0;
    return it;
  endfunction

  virtual function void bus2reg(uvm_sequence_item bus_item, ref uvm_reg_bus_op rw);
    axil_item it;
    if (!$cast(it, bus_item)) begin
      `uvm_fatal("AXIL_ADAPT", "not an axil_item")
      return;
    end
    rw.kind    = (it.kind == AXIL_READ) ? UVM_READ : UVM_WRITE;
    rw.addr    = it.addr;
    rw.data    = it.data;
    rw.byte_en = it.strb;
    rw.n_bits  = 32;
    rw.status  = (it.resp === AXIL_OKAY && !it.aborted) ? UVM_IS_OK : UVM_NOT_OK;
  endfunction

endclass
