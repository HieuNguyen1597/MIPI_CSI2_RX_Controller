// File        : axi4_slave.svh
// Description : Subordinate side of the AXI4 write channels. Addresses and data beats are taken
//               independently, so a data beat may come before its address (IHI0022H A3.3.1);
//               the beats are assigned to the addresses in order. Once a burst has its address
//               and all its beats, its bytes with a strobe set are written into the memory and
//               its response is queued; responses are returned in that order, after b_wait
//               cycles. The handshakes are sampled and the outputs driven on the rising edge of
//               aclk; while aresetn is low everything queued is dropped and the outputs are low.

class axi4_slave extends uvm_component;

  `uvm_component_utils(axi4_slave)

  axi4_vif_t vif;
  axi4_cfg   cfg;
  axi4_mem   mem;

  typedef struct {
    logic [AXI4_ID_W-1:0] id;
    logic [1:0]           resp;
    longint unsigned      due;
  } b_t;

  local axi4_burst              aw_q [$];
  local logic [AXI4_DATA_W-1:0] wd_q [$];
  local logic [AXI4_STRB_W-1:0] ws_q [$];
  local b_t                     b_q [$];
  local longint unsigned        cyc;
  local int unsigned            aw_hold, w_hold;
  local int unsigned            n_bursts, n_err;

  function new(string name, uvm_component parent);
    super.new(name, parent);
  endfunction

  task run_phase(uvm_phase phase);
    forever begin
      bit aw_hs, w_hs, b_hs;
      @(posedge vif.aclk);
      cyc++;
      if (vif.aresetn !== 1'b1) begin
        reset_state();
        continue;
      end
      aw_hs = (vif.awvalid === 1'b1 && vif.awready === 1'b1);
      w_hs  = (vif.wvalid === 1'b1 && vif.wready === 1'b1);
      b_hs  = (vif.bvalid === 1'b1 && vif.bready === 1'b1);
      if (aw_hs) take_aw();
      if (w_hs) begin
        wd_q.push_back(vif.wdata);
        ws_q.push_back(vif.wstrb);
        w_hold = cfg.pick(cfg.w_wait_min, cfg.w_wait_max);
      end
      complete();
      drive_ready(aw_hs, w_hs);
      drive_b(b_hs);
    end
  endtask

  local function void reset_state();
    aw_q.delete();
    wd_q.delete();
    ws_q.delete();
    b_q.delete();
    aw_hold = 0;
    w_hold  = 0;
    vif.awready <= 1'b0;
    vif.wready  <= 1'b0;
    vif.bvalid  <= 1'b0;
    vif.bid     <= '0;
    vif.bresp   <= '0;
  endfunction

  local function void take_aw();
    axi4_burst b = axi4_burst::type_id::create("burst");
    b.id    = vif.awid;
    b.addr  = vif.awaddr;
    b.len   = vif.awlen;
    b.size  = vif.awsize;
    b.burst = vif.awburst;
    aw_q.push_back(b);
    aw_hold = cfg.pick(cfg.aw_wait_min, cfg.aw_wait_max);
  endfunction

  // Bursts with their address and every beat are written into the memory.
  local function void complete();
    while (aw_q.size() != 0 && wd_q.size() >= aw_q[0].beats()) begin
      axi4_burst b = aw_q.pop_front();
      b_t        r;
      for (int unsigned i = 0; i < b.beats(); i++) begin
        logic [AXI4_DATA_W-1:0] d    = wd_q.pop_front();
        logic [AXI4_STRB_W-1:0] s    = ws_q.pop_front();
        longint unsigned        base = b.beat_addr(i) / AXI4_STRB_W * AXI4_STRB_W;
        for (int k = 0; k < AXI4_STRB_W; k++)
          if (s[k] === 1'b1) mem.write_byte(base + k, d[8 * k +: 8]);
      end
      r.id   = b.id;
      r.resp = cfg.resp_for(longint'(b.addr));
      r.due  = cyc + cfg.pick(cfg.b_wait_min, cfg.b_wait_max);
      if (r.resp != AXI4_OKAY) n_err++;
      n_bursts++;
      b_q.push_back(r);
    end
  endfunction

  local function void drive_ready(bit aw_hs, bit w_hs);
    bit stall = cfg.stalled();
    if (!aw_hs && aw_hold != 0) aw_hold--;
    if (!w_hs && w_hold != 0) w_hold--;
    vif.awready <= !stall && aw_hold == 0;
    vif.wready  <= !stall && w_hold == 0;
  endfunction

  local function void drive_b(bit b_hs);
    bit showing = (vif.bvalid === 1'b1) && !b_hs;
    if (b_hs) void'(b_q.pop_front());
    if (showing) return;
    if (b_q.size() != 0 && b_q[0].due <= cyc) begin
      vif.bid    <= b_q[0].id;
      vif.bresp  <= b_q[0].resp;
      vif.bvalid <= 1'b1;
    end
    else vif.bvalid <= 1'b0;
  endfunction

  function void report_phase(uvm_phase phase);
    `uvm_info("AXI4_SLAVE", $sformatf("%0d bursts written, %0d answered with an error, %0d pages",
                                      n_bursts, n_err, mem.pages()), UVM_LOW)
  endfunction

endclass
