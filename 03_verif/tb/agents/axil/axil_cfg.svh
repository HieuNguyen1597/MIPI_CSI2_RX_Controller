// File        : axil_cfg.svh
// Description : Configuration of the axil agent.

class axil_cfg extends uvm_object;

  `uvm_object_utils(axil_cfg)

  bit          is_active     = 1'b1;
  bit          checks_on     = 1'b1;
  // A response that takes longer than this, in lite_aclk cycles, is reported as an error.
  int unsigned resp_timeout  = 1000;

  function new(string name = "axil_cfg");
    super.new(name);
  endfunction

endclass
