// File        : clk_rst_seq.svh
// Description : clk_rst sequences.
//               clk_rst_op_seq     one reset action
//               clk_rst_reset_seq  both resets low for hold_ns, then lite_aresetn released and,
//                                  unless release_core is 0, resetn released release_gap_ns later

class clk_rst_op_seq extends uvm_sequence #(clk_rst_item);

  `uvm_object_utils(clk_rst_op_seq)

  clk_rst_target_e target = CLK_RST_CORE;
  clk_rst_op_e     op     = CLK_RST_RELEASE;

  function new(string name = "clk_rst_op_seq");
    super.new(name);
  endfunction

  task body();
    req = clk_rst_item::type_id::create("req");
    start_item(req);
    req.target = target;
    req.op     = op;
    finish_item(req);
  endtask

endclass

class clk_rst_reset_seq extends uvm_sequence #(clk_rst_item);

  `uvm_object_utils(clk_rst_reset_seq)

  real hold_ns        = 100.0;
  real release_gap_ns = 50.0;
  bit  release_core   = 1'b1;

  function new(string name = "clk_rst_reset_seq");
    super.new(name);
  endfunction

  task body();
    do_op(CLK_RST_CORE, CLK_RST_ASSERT);
    do_op(CLK_RST_LITE, CLK_RST_ASSERT);
    #(hold_ns);
    do_op(CLK_RST_LITE, CLK_RST_RELEASE);
    if (release_core) begin
      #(release_gap_ns);
      do_op(CLK_RST_CORE, CLK_RST_RELEASE);
    end
  endtask

  local task do_op(clk_rst_target_e target, clk_rst_op_e op);
    req = clk_rst_item::type_id::create("req");
    start_item(req);
    req.target = target;
    req.op     = op;
    finish_item(req);
  endtask

endclass
