// File        : phy_pad_if.sv
// Description : Lane pad controls of the PHY harness, driven by the pad driver of the csi2_tx
//               agent. Each pair is one control {drv[1:0], n, p}: drv 0 = released, 1 = LP,
//               2 = HS. Every lane starts in LP-11. Data lane x is at dat_pad[4x+3:4x].
`timescale 1ns/1fs

interface phy_pad_if;

  localparam logic [3:0] PAD_LP11 = {2'd1, 1'b1, 1'b1};

  logic [3:0]  clk_pad = PAD_LP11;
  logic [15:0] dat_pad = {4{PAD_LP11}};

endinterface
