// File        : clk_rst_driver.svh
// Description : Runs the clocks for the whole simulation and applies the reset items. axis_aclk
//               runs all the time, also during soft_reset, and is not related to any other clock.

class clk_rst_driver extends uvm_driver #(clk_rst_item);

  `uvm_component_utils(clk_rst_driver)

  virtual clk_rst_if vif;
  clk_rst_cfg        cfg;

  function new(string name, uvm_component parent);
    super.new(name, parent);
  endfunction

  task run_phase(uvm_phase phase);
    fork
      run_clock(0, cfg.sys_mhz);
      run_clock(1, cfg.mm_mhz);
      run_clock(2, cfg.lite_mhz);
      run_clock(4, cfg.axis_mhz);
      if (cfg.cfg_clk_on) run_clock(3, cfg.cfg_mhz);
    join_none
    forever begin
      seq_item_port.get_next_item(req);
      `uvm_info("CLK_RST", req.convert2string(), UVM_MEDIUM)
      apply(req);
      seq_item_port.item_done();
    end
  endtask

  // The first edge comes after a random part of one period.
  local task run_clock(int unsigned which, real mhz);
    realtime half = 500.0 / mhz;
    #(2.0 * half * $urandom_range(999) / 1000.0);
    forever begin
      #(half);
      toggle(which);
    end
  endtask

  local function void toggle(int unsigned which);
    case (which)
      0:       vif.sys_clk   = ~vif.sys_clk;
      1:       vif.mm_aclk   = ~vif.mm_aclk;
      2:       vif.lite_aclk = ~vif.lite_aclk;
      4:       vif.axis_aclk = ~vif.axis_aclk;
      default: vif.cfg_clk   = ~vif.cfg_clk;
    endcase
  endfunction

  local task apply(clk_rst_item it);
    case ({it.target == CLK_RST_LITE, it.op == CLK_RST_RELEASE})
      2'b00: begin
        vif.resetn       = 1'b0;
        vif.axis_aresetn = 1'b0;
      end
      2'b01: begin
        vif.resetn = 1'b1;
        @(posedge vif.axis_aclk);
        vif.axis_aresetn <= 1'b1;
      end
      2'b10: vif.lite_aresetn = 1'b0;
      default: begin
        @(posedge vif.lite_aclk);
        vif.lite_aresetn <= 1'b1;
      end
    endcase
  endtask

endclass
