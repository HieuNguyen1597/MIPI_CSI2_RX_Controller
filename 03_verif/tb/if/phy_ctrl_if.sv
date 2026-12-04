// File        : phy_ctrl_if.sv
// Description : PHY inputs that the SoC sets in a real system, driven by the phy_ctrl agent, and
//               the PHY test interface. The PHY starts in shutdown with its test registers cleared.
//               state_main is the main power state of the PHY, for observation only.
`timescale 1ns/1fs

interface phy_ctrl_if;

  logic       shutdownz       = 1'b0;
  logic [6:0] hsfreqrange     = 7'h2C;   // 1500 Mb/s
  logic [7:0] cfgclkfreqrange = 8'h28;   // 27 MHz cfg_clk
  logic       testclk         = 1'b0;
  logic       testclr         = 1'b1;
  logic       testen          = 1'b0;
  logic [7:0] testdin         = '0;
  logic [7:0] testdout;
  logic [3:0] state_main;

endinterface
