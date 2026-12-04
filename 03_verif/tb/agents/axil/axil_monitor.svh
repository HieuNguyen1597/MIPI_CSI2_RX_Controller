// File        : axil_monitor.svh
// Description : Rebuilds each AXI4-Lite transaction from the handshakes and publishes it on ap when
//               its response is accepted. Everything in progress is dropped while lite_aresetn
//               is low.

class axil_monitor extends uvm_monitor;

  `uvm_component_utils(axil_monitor)

  virtual axil_if               vif;
  uvm_analysis_port #(axil_item) ap;

  local axil_item aw_q[$];
  local axil_item w_q[$];
  local axil_item ar_q[$];
  local bit       ar_seen;      // ARVALID of the next read already seen
  local bit       ar_during_wr;
  local longint unsigned n_cyc;
  local longint unsigned wr_acc_cyc;
  local realtime  wr_acc_t;
  local bit       wr_acc;       // address and data of the write in progress accepted
  local bit       b_seen;
  local longint unsigned b_rise_cyc;

  function new(string name, uvm_component parent);
    super.new(name, parent);
    ap = new("ap", this);
  endfunction

  task run_phase(uvm_phase phase);
    forever begin
      @(posedge vif.aclk);
      if (vif.aresetn !== 1'b1) begin
        aw_q.delete();
        w_q.delete();
        ar_q.delete();
        ar_seen = 1'b0;
        wr_acc  = 1'b0;
        b_seen  = 1'b0;
        continue;
      end
      sample();
    end
  endtask

  local function void sample();
    axil_item it;
    bit       wr_busy = vif.awvalid === 1'b1 || vif.wvalid === 1'b1 || aw_q.size() > 0 ||
                        w_q.size() > 0;
    if (vif.arvalid === 1'b1 && !ar_seen) begin
      ar_seen      = 1'b1;
      ar_during_wr = wr_busy;
    end
    if (vif.awvalid === 1'b1 && vif.awready === 1'b1) begin
      it      = axil_item::type_id::create("wr");
      it.kind = AXIL_WRITE;
      it.addr = vif.awaddr;
      it.prot = vif.awprot;
      aw_q.push_back(it);
    end
    if (vif.wvalid === 1'b1 && vif.wready === 1'b1) begin
      it      = axil_item::type_id::create("wd");
      it.data = vif.wdata;
      it.strb = vif.wstrb;
      w_q.push_back(it);
    end
    n_cyc++;
    if (!wr_acc && aw_q.size() > 0 && w_q.size() > 0) begin
      wr_acc     = 1'b1;
      wr_acc_cyc = n_cyc;
      wr_acc_t   = $realtime;
    end
    if (wr_acc && !b_seen && vif.bvalid === 1'b1) begin
      b_seen     = 1'b1;
      b_rise_cyc = n_cyc;
    end
    if (vif.bvalid === 1'b1 && vif.bready === 1'b1) begin
      if (aw_q.size() == 0 || w_q.size() == 0)
        `uvm_error("AXIL_MON", "write response without an accepted address and data")
      else begin
        axil_item d = w_q.pop_front();
        it        = aw_q.pop_front();
        it.data   = d.data;
        it.strb   = d.strb;
        it.resp   = vif.bresp;
        it.t_req  = wr_acc_t;
        it.b_wait = int'(b_rise_cyc - wr_acc_cyc);
        wr_acc    = 1'b0;
        b_seen    = 1'b0;
        `uvm_info("AXIL_MON", it.convert2string(), UVM_HIGH)
        ap.write(it);
      end
    end
    if (vif.arvalid === 1'b1 && vif.arready === 1'b1) begin
      it            = axil_item::type_id::create("rd");
      it.kind       = AXIL_READ;
      it.addr       = vif.araddr;
      it.prot       = vif.arprot;
      it.concurrent = ar_during_wr;
      it.t_req      = $realtime;
      ar_q.push_back(it);
      ar_seen = 1'b0;
    end
    if (vif.rvalid === 1'b1 && vif.rready === 1'b1) begin
      if (ar_q.size() == 0)
        `uvm_error("AXIL_MON", "read data without an accepted address")
      else begin
        it      = ar_q.pop_front();
        it.data = vif.rdata;
        it.resp = vif.rresp;
        `uvm_info("AXIL_MON", it.convert2string(), UVM_HIGH)
        ap.write(it);
      end
    end
  endfunction

endclass
