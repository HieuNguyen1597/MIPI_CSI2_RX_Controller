// File        : phy_ctrl_driver.svh
// Description : Drives phy_ctrl_if. hsfreqrange and cfgclkfreqrange are set at time 0 and kept.
//               Test interface: a code is taken on a falling edge of testclk with testen high,
//               data on a rising edge with testen low. A 12-bit address is sent as code 0x00,
//               the address MSBs as data, then the address LSBs as code. testdout shows the
//               register at that address.

class phy_ctrl_driver extends uvm_driver #(phy_ctrl_item);

  `uvm_component_utils(phy_ctrl_driver)

  virtual phy_ctrl_if vif;
  phy_ctrl_cfg        cfg;
  local realtime      half;

  function new(string name, uvm_component parent);
    super.new(name, parent);
  endfunction

  task run_phase(uvm_phase phase);
    int code = cfg.hsfreqrange();
    if (code < 0)
      `uvm_fatal("PHY_CTRL", $sformatf("no hsfreqrange code for %0d Mb/s", cfg.rate_mbps))
    vif.hsfreqrange     = 7'(code);
    vif.cfgclkfreqrange = cfg.cfgclkfreqrange();
    half = 500.0 / cfg.testclk_mhz;
    forever begin
      seq_item_port.get_next_item(req);
      case (req.kind)
        PHY_CTRL_TESTCLR: begin
          vif.testclr = 1'b1;
          #(cfg.testclr_ns);
          vif.testclr = 1'b0;
        end
        PHY_CTRL_WRITE: test_write(req.addr, req.data);
        PHY_CTRL_READ:  test_read(req.addr, req.rd_data);
        default:        vif.shutdownz = req.data[0];
      endcase
      `uvm_info("PHY_CTRL", req.convert2string(), UVM_MEDIUM)
      seq_item_port.item_done();
    end
  endtask

  local task send_addr(logic [11:0] addr);
    vif.testen  = 1'b1;
    vif.testdin = 8'h00;
    vif.testclk = 1'b1;
    #(half);
    vif.testclk = 1'b0;
    #(half);
    vif.testen  = 1'b0;
    vif.testdin = {4'h0, addr[11:8]};
    vif.testclk = 1'b1;
    #(half);
    vif.testen  = 1'b1;
    vif.testdin = addr[7:0];
    vif.testclk = 1'b0;
    #(half);
  endtask

  local task test_write(logic [11:0] addr, logic [7:0] data);
    send_addr(addr);
    vif.testen  = 1'b0;
    vif.testdin = data;
    vif.testclk = 1'b1;
    #(half);
    vif.testclk = 1'b0;
    #(half);
  endtask

  local task test_read(logic [11:0] addr, output logic [7:0] data);
    send_addr(addr);
    vif.testen = 1'b0;
    #(half);
    data = vif.testdout;
  endtask

endclass
