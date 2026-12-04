// File        : axi4_if.sv
// Description : AXI4 write channels of the DMA (mm_aclk). The memory side starts idle.
`timescale 1ns/1fs

interface axi4_if #(
  parameter int ADDR_W = 32,
  parameter int DATA_W = 64,
  parameter int ID_W   = 2
) (input logic aclk, input logic aresetn);

  logic [ADDR_W-1:0]   awaddr;
  logic [ID_W-1:0]     awid;
  logic [7:0]          awlen;
  logic [1:0]          awburst;
  logic                awlock;
  logic [2:0]          awsize;
  logic [3:0]          awcache;
  logic [2:0]          awprot;
  logic [3:0]          awqos;
  logic                awvalid;
  logic                awready = 1'b0;
  logic [DATA_W-1:0]   wdata;
  logic [DATA_W/8-1:0] wstrb;
  logic                wlast;
  logic                wvalid;
  logic                wready  = 1'b0;
  logic [ID_W-1:0]     bid     = '0;
  logic [1:0]          bresp   = '0;
  logic                bvalid  = 1'b0;
  logic                bready;

endinterface
