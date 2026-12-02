// File        : axi4_pkg.sv
// Description : axi4 agent: an AXI4 subordinate memory for a write-only manager. The slave
//               drives AWREADY, WREADY and the write response with configurable waits, writes the
//               data into a sparse byte memory and can answer chosen bursts with SLVERR or DECERR.
//               The monitor publishes every completed burst. The agent knows only the AXI4 write
//               channels, not the manager behind them. The bus widths are those of the interface
//               instance: AXI4_ADDR_WIDTH, AXI4_DATA_WIDTH and AXI4_ID_WIDTH (defaults 32, 64, 2)
//               may be defined to match another build.
`timescale 1ns/1fs

package axi4_pkg;

  import uvm_pkg::*;
  `include "uvm_macros.svh"

`ifdef AXI4_ADDR_WIDTH
  localparam int AXI4_ADDR_W = `AXI4_ADDR_WIDTH;
`else
  localparam int AXI4_ADDR_W = 32;
`endif
`ifdef AXI4_DATA_WIDTH
  localparam int AXI4_DATA_W = `AXI4_DATA_WIDTH;
`else
  localparam int AXI4_DATA_W = 64;
`endif
`ifdef AXI4_ID_WIDTH
  localparam int AXI4_ID_W = `AXI4_ID_WIDTH;
`else
  localparam int AXI4_ID_W = 2;
`endif
  localparam int AXI4_STRB_W = AXI4_DATA_W / 8;

  typedef virtual axi4_if #(.ADDR_W(AXI4_ADDR_W), .DATA_W(AXI4_DATA_W), .ID_W(AXI4_ID_W))
    axi4_vif_t;

  typedef enum logic [1:0] {
    AXI4_OKAY = 2'b00, AXI4_EXOKAY = 2'b01, AXI4_SLVERR = 2'b10, AXI4_DECERR = 2'b11
  } axi4_resp_e;

  `include "axi4_cfg.svh"
  `include "axi4_burst.svh"
  `include "axi4_mem.svh"
  `include "axi4_slave.svh"
  `include "axi4_monitor.svh"
  `include "axi4_agent.svh"

endpackage
