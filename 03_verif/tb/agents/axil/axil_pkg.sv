// File        : axil_pkg.sv
// Description : axil agent: AXI4-Lite manager on the register port of the DUT. The driver runs one
//               item at a time; an item is a read, a write, or a write and a read presented in
//               the same cycle. The monitor publishes each completed transaction, and
//               axil_checker checks the protocol on every lite_aclk edge.
`timescale 1ns/1fs

package axil_pkg;

  import uvm_pkg::*;
  `include "uvm_macros.svh"

  typedef enum {AXIL_WRITE, AXIL_READ, AXIL_WRITE_READ} axil_kind_e;

  localparam logic [1:0] AXIL_OKAY   = 2'b00;
  localparam logic [1:0] AXIL_EXOKAY = 2'b01;
  localparam logic [1:0] AXIL_SLVERR = 2'b10;
  localparam logic [1:0] AXIL_DECERR = 2'b11;

  `include "axil_cfg.svh"
  `include "axil_item.svh"
  `include "axil_driver.svh"
  `include "axil_monitor.svh"
  `include "axil_checker.svh"
  `include "axil_agent.svh"
  `include "axil_reg_adapter.svh"
  `include "axil_seq.svh"

endpackage
