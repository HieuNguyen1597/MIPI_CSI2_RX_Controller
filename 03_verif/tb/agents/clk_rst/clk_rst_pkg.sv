// File        : clk_rst_pkg.sv
// Description : clk_rst agent: free-running clocks, each started at a random phase, and the resetn
//               and lite_aresetn controls. resetn is asserted and released at once (it is
//               asynchronous); lite_aresetn is released on a rising edge of lite_aclk.
`timescale 1ns/1fs

package clk_rst_pkg;

  import uvm_pkg::*;
  `include "uvm_macros.svh"

  typedef enum {CLK_RST_CORE, CLK_RST_LITE} clk_rst_target_e;   // resetn, lite_aresetn
  typedef enum {CLK_RST_ASSERT, CLK_RST_RELEASE} clk_rst_op_e;

  `include "clk_rst_cfg.svh"
  `include "clk_rst_item.svh"
  `include "clk_rst_driver.svh"
  `include "clk_rst_agent.svh"
  `include "clk_rst_seq.svh"

endpackage
