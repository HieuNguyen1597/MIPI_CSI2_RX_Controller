// File        : axis_if.sv
// Description : AXI4-Stream output of the DUT toward the ISP (axis_aclk), 16 bits wide. TREADY is
//               driven by the axis agent.
`timescale 1ns/1fs

interface axis_if (input logic aclk, input logic aresetn);

  logic [15:0] tdata;
  logic        tvalid;
  logic        tready;
  logic        tlast;
  logic [1:0]  tuser;
  logic [1:0]  tid;
  logic [1:0]  tkeep;

endinterface
