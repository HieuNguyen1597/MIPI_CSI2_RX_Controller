// File        : clk_rst_item.svh
// Description : One reset action: assert or release resetn or lite_aresetn.

class clk_rst_item extends uvm_sequence_item;

  `uvm_object_utils(clk_rst_item)

  clk_rst_target_e target = CLK_RST_CORE;
  clk_rst_op_e     op     = CLK_RST_ASSERT;

  function new(string name = "clk_rst_item");
    super.new(name);
  endfunction

  function string convert2string();
    return $sformatf("%s %s", op == CLK_RST_ASSERT ? "assert" : "release",
                     target == CLK_RST_CORE ? "resetn" : "lite_aresetn");
  endfunction

endclass
