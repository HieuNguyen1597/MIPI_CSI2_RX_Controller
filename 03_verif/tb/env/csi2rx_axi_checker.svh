// File        : csi2rx_axi_checker.svh
// Description : axi_checker: the AXI4 write channels of the DMA.
//               Protocol (IHI0022H), sampled on the rising edge of mm_aclk out of reset:
//               - AWVALID, WVALID and BREADY are never X; the address and control while AWVALID
//                 is high, and WLAST, WSTRB and the bytes it enables while WVALID is high, are
//                 never X;
//               - once high, AWVALID and WVALID stay high with the same address, control and
//                 data until the handshake;
//               - BREADY is held at 1 (MAS 6.15);
//               - each burst has len + 1 beats, WLAST on the last one only.
//               DMA rules of each burst (MAS 6.15):
//               - INCR, AWSIZE of the bus width, AWLOCK 0, AWCACHE 0011, the address on 8 bytes;
//               - no 4 KB boundary inside the burst;
//               - at most max_burst_len + 1 beats as sampled at the claim of the buffer, and at
//                 most META_MAX_BURST_BEATS for a metadata burst;
//               - with AXI_DATA_WIDTH = 32, two W beats per 64-bit beat: an even number of beats,
//                 and the limit above taken as half of it in 64-bit beats, rounded down and at
//                 least one (MAS 6.15, DMA_ATTR);
//               - AWQOS and AWPROT as sampled at the claim;
//               - at most MAX_OUTSTANDING bursts with their address taken and no response.
//               Each burst then goes to the DMA model, for its response and for cg_dma.

class csi2rx_axi_checker extends uvm_subscriber #(axi4_burst);

  `uvm_component_utils(csi2rx_axi_checker)

  axi4_vif_t       vif;
  csi2rx_dut_cfg   dut;
  csi2rx_dma_model dma;
  realtime         cyc_ns = 5.0;
  // Self-check: the next fault bursts of a capture are checked against a limit of 0 beats.
  int unsigned     fault;

  local int unsigned n_bursts, n_err;

  function new(string name, uvm_component parent);
    super.new(name, parent);
  endfunction

  task run_phase(uvm_phase phase);
    logic                   awv_q, wv_q, awr_q, wr_q;
    logic [AXI4_ADDR_W-1:0] addr_q;
    logic [AXI4_ID_W-1:0]   id_q;
    logic [7:0]             len_q;
    logic [AXI4_DATA_W-1:0] data_q;
    logic [AXI4_STRB_W-1:0] strb_q;
    logic                   last_q;
    awv_q = 1'b0;
    wv_q  = 1'b0;
    forever begin
      @(posedge vif.aclk);
      if (vif.aresetn !== 1'b1) begin
        awv_q = 1'b0;
        wv_q  = 1'b0;
        continue;
      end
      if ($isunknown({vif.awvalid, vif.wvalid, vif.bready}))
        fail($sformatf("AWVALID %b WVALID %b BREADY %b", vif.awvalid, vif.wvalid, vif.bready));
      if (vif.bready !== 1'b1) fail("BREADY low");
      if (vif.awvalid === 1'b1 && $isunknown({vif.awid, vif.awaddr, vif.awlen, vif.awsize,
                                               vif.awburst, vif.awlock, vif.awcache,
                                               vif.awprot, vif.awqos}))
        fail("address channel has X with AWVALID");
      if (vif.wvalid === 1'b1) begin
        if ($isunknown({vif.wlast, vif.wstrb})) fail("WLAST or WSTRB has X with WVALID");
        else
          for (int k = 0; k < AXI4_STRB_W; k++)
            if (vif.wstrb[k] && $isunknown(vif.wdata[8 * k +: 8]))
              fail($sformatf("WDATA byte %0d has X with its strobe set", k));
      end
      if (awv_q === 1'b1 && awr_q !== 1'b1 &&
          (vif.awvalid !== 1'b1 || vif.awaddr !== addr_q || vif.awid !== id_q ||
           vif.awlen !== len_q))
        fail("AWVALID dropped or address changed before AWREADY");
      if (wv_q === 1'b1 && wr_q !== 1'b1 &&
          (vif.wvalid !== 1'b1 || vif.wdata !== data_q || vif.wstrb !== strb_q ||
           vif.wlast !== last_q))
        fail("WVALID dropped or data changed before WREADY");
      awv_q  = vif.awvalid;
      awr_q  = vif.awready;
      addr_q = vif.awaddr;
      id_q   = vif.awid;
      len_q  = vif.awlen;
      wv_q   = vif.wvalid;
      wr_q   = vif.wready;
      data_q = vif.wdata;
      strb_q = vif.wstrb;
      last_q = vif.wlast;
    end
  endtask

  function void write(axi4_burst t);
    csi2rx_dma_cap   c     = dma.cap[t.id[0]];
    int unsigned     bus   = AXI4_STRB_W;
    longint unsigned bytes = longint'(t.beats()) * bus;
    int unsigned     lim;
    string           s     = t.convert2string();
    n_bursts++;
    foreach (t.last[i])
      if (t.last[i] !== (i == t.beats() - 1))
        fail($sformatf("%s: WLAST %b on beat %0d of %0d", s, t.last[i], i, t.beats()));
    if (t.burst !== 2'b01 || t.size !== 3'($clog2(bus)) || t.lock !== 1'b0 ||
        t.cache !== 4'b0011)
      fail($sformatf("%s: expected INCR, size %0d, lock 0, cache 0011", s, $clog2(bus)));
    if (t.addr[2:0] !== 3'b000) fail($sformatf("%s: address not on 8 bytes", s));
    if (bus == 4 && t.beats() % 2 != 0)
      fail($sformatf("%s: %0d beats of 32 bits, not two per 64-bit beat", s, t.beats()));
    if (longint'(t.addr) / 4096 != (longint'(t.addr) + bytes - 1) / 4096)
      fail($sformatf("%s: crosses a 4 KB boundary", s));
    if (t.n_out > dut.max_outstanding)
      fail($sformatf("%s: %0d writes outstanding, MAX_OUTSTANDING %0d", s, t.n_out,
                     dut.max_outstanding));
    if (c != null) begin
      lim = c.mbl + 1;
      if (t.id[1] && lim > dut.meta_max_burst_beats) lim = dut.meta_max_burst_beats;
      if (bus == 4) lim = (lim < 4) ? 2 : lim / 2 * 2;
      if (fault != 0) begin
        fault--;
        lim = 0;
      end
      if (t.beats() > lim) fail($sformatf("%s: %0d beats, at most %0d", s, t.beats(), lim));
      if (t.qos !== c.qos || t.prot !== c.prot)
        fail($sformatf("%s: AWQOS %0d AWPROT %b, sampled at the claim %0d %b", s, t.qos, t.prot,
                       c.qos, c.prot));
    end
    dma.bresp(t);
    dma.cov_burst(t, cyc_ns);
  endfunction

  local function void fail(string msg);
    n_err++;
    `uvm_error("AXI_CHK", msg)
  endfunction

  function void report_phase(uvm_phase phase);
    `uvm_info("AXI_CHK", $sformatf("%0d bursts checked, %0d errors", n_bursts, n_err), UVM_LOW)
  endfunction

endclass
