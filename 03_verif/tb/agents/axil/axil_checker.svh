// File        : axil_checker.svh
// Description : AXI4-Lite protocol on every rising edge of lite_aclk:
//               - no X or Z on VALID and READY out of reset, nor on the response and read data;
//                 BVALID and RVALID low while lite_aresetn is low;
//               - VALID and its payload held until READY, on all five channels;
//               - BRESP and RRESP are OKAY or DECERR; no response without its request;
//               - one transaction at a time: at most one address, data and read address accepted
//                 and not yet answered, and never BVALID and RVALID together.
//               Self-check: the next fault write responses are taken as SLVERR.

class axil_checker extends uvm_component;

  `uvm_component_utils(axil_checker)

  virtual axil_if vif;
  int unsigned    fault;

  local int unsigned aw_open, w_open, ar_open;
  local bit          awvalid, awready, wvalid, wready, bvalid, bready;
  local bit          arvalid, arready, rvalid, rready;
  local logic [11:0] awaddr, araddr;
  local logic [2:0]  awprot, arprot;
  local logic [31:0] wdata, rdata;
  local logic [3:0]  wstrb;
  local logic [1:0]  bresp, rresp;
  local int unsigned n_err;

  function new(string name, uvm_component parent);
    super.new(name, parent);
  endfunction

  task run_phase(uvm_phase phase);
    forever begin
      @(posedge vif.aclk);
      if (vif.aresetn !== 1'b1) begin
        if (vif.aresetn === 1'b0 && (vif.bvalid !== 1'b0 || vif.rvalid !== 1'b0))
          fail($sformatf("BVALID %b RVALID %b during reset", vif.bvalid, vif.rvalid));
        aw_open = 0;
        w_open  = 0;
        ar_open = 0;
        {awvalid, wvalid, bvalid, arvalid, rvalid} = '0;
        continue;
      end
      check_signals();
    end
  endtask

  local function void check_signals();
    logic [1:0] br = vif.bresp;
    if (vif.bvalid === 1'b1 && fault != 0 && !bvalid) begin
      fault--;
      br = AXIL_SLVERR;
    end
    if ($isunknown({vif.awvalid, vif.wvalid, vif.bready, vif.arvalid, vif.rready}))
      fail("X or Z on a manager VALID or READY");
    if ($isunknown({vif.awready, vif.wready, vif.bvalid, vif.arready, vif.rvalid}))
      fail("X or Z on a subordinate VALID or READY");

    // Held until accepted.
    if (awvalid && !awready && (vif.awvalid !== 1'b1 || vif.awaddr !== awaddr ||
                                vif.awprot !== awprot))
      fail("AWVALID or the write address changed before AWREADY");
    if (wvalid && !wready && (vif.wvalid !== 1'b1 || vif.wdata !== wdata || vif.wstrb !== wstrb))
      fail("WVALID or the write data changed before WREADY");
    if (arvalid && !arready && (vif.arvalid !== 1'b1 || vif.araddr !== araddr ||
                                vif.arprot !== arprot))
      fail("ARVALID or the read address changed before ARREADY");
    if (bvalid && !bready && (vif.bvalid !== 1'b1 || vif.bresp !== bresp))
      fail("BVALID or BRESP changed before BREADY");
    if (rvalid && !rready && (vif.rvalid !== 1'b1 || vif.rdata !== rdata || vif.rresp !== rresp))
      fail("RVALID, RDATA or RRESP changed before RREADY");

    // Responses.
    if (vif.bvalid === 1'b1) begin
      if (aw_open == 0 || w_open == 0)
        fail("BVALID before the write address and data were accepted");
      if (br !== AXIL_OKAY && br !== AXIL_DECERR)
        fail($sformatf("BRESP %b", br));
    end
    if (vif.rvalid === 1'b1) begin
      if (ar_open == 0)
        fail("RVALID before the read address was accepted");
      if (vif.rresp !== AXIL_OKAY && vif.rresp !== AXIL_DECERR)
        fail($sformatf("RRESP %b", vif.rresp));
      if ($isunknown(vif.rdata))
        fail($sformatf("RDATA %h", vif.rdata));
    end
    if (vif.bvalid === 1'b1 && vif.rvalid === 1'b1)
      fail("BVALID and RVALID together");

    // Open requests after this edge.
    if (vif.awvalid === 1'b1 && vif.awready === 1'b1) aw_open++;
    if (vif.wvalid === 1'b1 && vif.wready === 1'b1)   w_open++;
    if (vif.arvalid === 1'b1 && vif.arready === 1'b1) ar_open++;
    if (vif.bvalid === 1'b1 && vif.bready === 1'b1) begin
      if (aw_open > 0) aw_open--;
      if (w_open > 0)  w_open--;
    end
    if (vif.rvalid === 1'b1 && vif.rready === 1'b1 && ar_open > 0) ar_open--;
    if (aw_open > 1 || w_open > 1 || ar_open > 1)
      fail($sformatf("%0d write addresses, %0d write data, %0d read addresses accepted",
                     aw_open, w_open, ar_open));

    {awvalid, awready, awaddr, awprot} = {vif.awvalid, vif.awready, vif.awaddr, vif.awprot};
    {wvalid, wready, wdata, wstrb}     = {vif.wvalid, vif.wready, vif.wdata, vif.wstrb};
    {bvalid, bready, bresp}            = {vif.bvalid, vif.bready, vif.bresp};
    {arvalid, arready, araddr, arprot} = {vif.arvalid, vif.arready, vif.araddr, vif.arprot};
    {rvalid, rready, rdata, rresp}     = {vif.rvalid, vif.rready, vif.rdata, vif.rresp};
  endfunction

  local function void fail(string msg);
    n_err++;
    `uvm_error("AXIL_CHK", msg)
  endfunction

  function void report_phase(uvm_phase phase);
    `uvm_info("AXIL_CHK", $sformatf("%0d protocol errors", n_err), UVM_LOW)
  endfunction

endclass
