// File        : clk_rst_if.sv
// Description : Clocks and resets driven by the clk_rst agent. rxbyteclkhs is not here: it comes
//               from the PHY model or from the PPI driver.
`timescale 1ns/1fs

interface clk_rst_if;

  logic sys_clk      = 1'b0;
  logic mm_aclk      = 1'b0;
  logic lite_aclk    = 1'b0;
  logic axis_aclk    = 1'b0;   // ISP clock of the AXI4-Stream output
  logic cfg_clk      = 1'b0;   // cfg_clk and ref_clk of the PHY
  logic resetn       = 1'b0;
  logic lite_aresetn = 1'b0;
  logic axis_aresetn = 1'b0;   // reset of the ISP side, follows resetn

endinterface
