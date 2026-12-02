// File        : axil_driver.svh
// Description : AXI4-Lite manager. Drives one item at a time from a rising edge of lite_aclk. An
//               item is cut short when lite_aresetn falls, and none starts while it is low.

class axil_driver extends uvm_driver #(axil_item);

  `uvm_component_utils(axil_driver)

  virtual axil_if vif;
  axil_cfg        cfg;

  function new(string name, uvm_component parent);
    super.new(name, parent);
  endfunction

  task run_phase(uvm_phase phase);
    idle();
    forever begin
      seq_item_port.get_next_item(req);
      `uvm_info("AXIL", {"start ", req.convert2string()}, UVM_HIGH)
      wait (vif.aresetn === 1'b1);
      @(posedge vif.aclk);
      req.aborted = 1'b0;
      fork
        drive(req);
        begin
          @(negedge vif.aresetn);
          req.aborted = 1'b1;
        end
      join_any
      disable fork;
      if (req.aborted) idle();
      `uvm_info("AXIL", req.convert2string(), UVM_HIGH)
      seq_item_port.item_done();
    end
  endtask

  local function void idle();
    vif.awvalid <= 1'b0;
    vif.wvalid  <= 1'b0;
    vif.bready  <= 1'b0;
    vif.arvalid <= 1'b0;
    vif.rready  <= 1'b0;
  endfunction

  local task drive(axil_item it);
    case (it.kind)
      AXIL_WRITE: write(it.addr, it.data, it.strb, it.prot, it.aw_delay, it.w_delay, it.b_delay,
                        it.resp);
      AXIL_READ:  read(it.addr, it.prot, it.ar_delay, it.r_delay, it.data, it.resp);
      default:
        fork
          write(it.addr, it.data, it.strb, it.prot, 0, 0, it.b_delay, it.resp);
          read(it.rd_addr, it.rd_prot, 0, it.r_delay, it.rd_data, it.rd_resp);
        join
    endcase
  endtask

  local task write(logic [11:0] addr, logic [31:0] data, logic [3:0] strb, logic [2:0] prot,
                   int unsigned aw_delay, int unsigned w_delay, int unsigned b_delay,
                   output logic [1:0] resp);
    int unsigned n;
    fork
      begin
        repeat (aw_delay) @(posedge vif.aclk);
        vif.awaddr  <= addr;
        vif.awprot  <= prot;
        vif.awvalid <= 1'b1;
        n = 0;
        do begin
          @(posedge vif.aclk);
          n++;
        end while (vif.awready !== 1'b1 && !timed_out("AWREADY", n));
        vif.awvalid <= 1'b0;
      end
      begin
        int unsigned m = 0;
        repeat (w_delay) @(posedge vif.aclk);
        vif.wdata  <= data;
        vif.wstrb  <= strb;
        vif.wvalid <= 1'b1;
        do begin
          @(posedge vif.aclk);
          m++;
        end while (vif.wready !== 1'b1 && !timed_out("WREADY", m));
        vif.wvalid <= 1'b0;
      end
    join
    repeat (b_delay) @(posedge vif.aclk);
    vif.bready <= 1'b1;
    n = 0;
    do begin
      @(posedge vif.aclk);
      n++;
    end while (vif.bvalid !== 1'b1 && !timed_out("BVALID", n));
    resp = vif.bresp;
    vif.bready <= 1'b0;
  endtask

  local task read(logic [11:0] addr, logic [2:0] prot, int unsigned ar_delay,
                  int unsigned r_delay, output logic [31:0] data, output logic [1:0] resp);
    int unsigned n = 0;
    repeat (ar_delay) @(posedge vif.aclk);
    vif.araddr  <= addr;
    vif.arprot  <= prot;
    vif.arvalid <= 1'b1;
    do begin
      @(posedge vif.aclk);
      n++;
    end while (vif.arready !== 1'b1 && !timed_out("ARREADY", n));
    vif.arvalid <= 1'b0;
    repeat (r_delay) @(posedge vif.aclk);
    vif.rready <= 1'b1;
    n = 0;
    do begin
      @(posedge vif.aclk);
      n++;
    end while (vif.rvalid !== 1'b1 && !timed_out("RVALID", n));
    data = vif.rdata;
    resp = vif.rresp;
    vif.rready <= 1'b0;
  endtask

  // Ends a wait at the limit, with an error.
  local function bit timed_out(string what, int unsigned cycles);
    if (cycles < cfg.resp_timeout) return 1'b0;
    `uvm_error("AXIL", $sformatf("no %s after %0d lite_aclk cycles", what, cycles))
    return 1'b1;
  endfunction

endclass
