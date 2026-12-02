// File        : axi4_monitor.svh
// Description : Rebuilds every write burst from the handshakes on the rising edge of aclk out of
//               reset: data beats are assigned to the addresses in order, and a response to the
//               oldest burst of its ID that has all its beats. The burst is published on ap at
//               its response. A response with no such burst is an error. aresetn low drops what
//               is in progress.

class axi4_monitor extends uvm_monitor;

  `uvm_component_utils(axi4_monitor)

  axi4_vif_t                      vif;
  uvm_analysis_port #(axi4_burst) ap;

  local axi4_burst              aw_q [$];
  local axi4_burst              wait_b [$];
  local logic [AXI4_DATA_W-1:0] wd_q [$];
  local logic [AXI4_STRB_W-1:0] ws_q [$];
  local logic                   wl_q [$];
  local realtime                wt_q [$];
  local int unsigned            n_out;
  local int unsigned            n_bursts;

  function new(string name, uvm_component parent);
    super.new(name, parent);
  endfunction

  function void build_phase(uvm_phase phase);
    super.build_phase(phase);
    ap = new("ap", this);
  endfunction

  // Bursts whose address has been taken and whose response has not.
  function int unsigned outstanding();
    return n_out;
  endfunction

  task run_phase(uvm_phase phase);
    forever begin
      @(posedge vif.aclk);
      if (vif.aresetn !== 1'b1) begin
        aw_q.delete();
        wait_b.delete();
        wd_q.delete();
        ws_q.delete();
        wl_q.delete();
        wt_q.delete();
        n_out = 0;
        continue;
      end
      if (vif.awvalid === 1'b1 && vif.awready === 1'b1) take_aw();
      if (vif.wvalid === 1'b1 && vif.wready === 1'b1) begin
        wd_q.push_back(vif.wdata);
        ws_q.push_back(vif.wstrb);
        wl_q.push_back(vif.wlast);
        wt_q.push_back($realtime);
      end
      assemble();
      if (vif.bvalid === 1'b1 && vif.bready === 1'b1) take_b();
    end
  endtask

  local function void take_aw();
    axi4_burst b = axi4_burst::type_id::create("burst");
    b.id    = vif.awid;
    b.addr  = vif.awaddr;
    b.len   = vif.awlen;
    b.size  = vif.awsize;
    b.burst = vif.awburst;
    b.lock  = vif.awlock;
    b.cache = vif.awcache;
    b.prot  = vif.awprot;
    b.qos   = vif.awqos;
    b.t_aw  = $realtime;
    b.n_out = ++n_out;
    aw_q.push_back(b);
  endfunction

  local function void assemble();
    while (aw_q.size() != 0 && wd_q.size() >= aw_q[0].beats()) begin
      axi4_burst b = aw_q.pop_front();
      repeat (b.beats()) begin
        b.data.push_back(wd_q.pop_front());
        b.strb.push_back(ws_q.pop_front());
        b.last.push_back(wl_q.pop_front());
        b.t_w = wt_q.pop_front();
      end
      wait_b.push_back(b);
    end
  endfunction

  local function void take_b();
    int        q [$] = wait_b.find_first_index(x) with (x.id == vif.bid);
    axi4_burst b;
    if (q.size() == 0) begin
      `uvm_error("AXI4_MON", $sformatf("write response for ID %0d with no burst waiting", vif.bid))
      return;
    end
    b = wait_b[q[0]];
    wait_b.delete(q[0]);
    b.resp = vif.bresp;
    b.t_b  = $realtime;
    if (n_out != 0) n_out--;
    n_bursts++;
    `uvm_info("AXI4_MON", b.convert2string(), UVM_HIGH)
    ap.write(b);
  endfunction

  function void report_phase(uvm_phase phase);
    `uvm_info("AXI4_MON", $sformatf("%0d write bursts", n_bursts), UVM_LOW)
    if (aw_q.size() != 0 || wait_b.size() != 0)
      `uvm_info("AXI4_MON", $sformatf("%0d bursts without data and %0d without a response",
                                      aw_q.size(), wait_b.size()), UVM_LOW)
  endfunction

endclass
