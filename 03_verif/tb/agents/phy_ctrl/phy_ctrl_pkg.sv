// File        : phy_ctrl_pkg.sv
// Description : phy_ctrl agent, PHY mode only: the PHY setup that the SoC does in a real system.
//               The driver sets hsfreqrange and cfgclkfreqrange for the line rate and clock, and
//               runs the testclr pulse, test register accesses and shutdownz. The monitor follows
//               the main power state of the PHY.
`timescale 1ns/1fs

package phy_ctrl_pkg;

  import uvm_pkg::*;
  `include "uvm_macros.svh"

  typedef enum {
    PHY_CTRL_TESTCLR, PHY_CTRL_WRITE, PHY_CTRL_READ, PHY_CTRL_SHUTDOWNZ
  } phy_ctrl_kind_e;

  // state_main values of the PHY power controller.
  localparam logic [3:0] PHY_ST_POWERDWN = 4'b0000;
  localparam logic [3:0] PHY_ST_IDLE     = 4'b0111;

  `include "phy_ctrl_cfg.svh"
  `include "phy_ctrl_item.svh"
  `include "phy_ctrl_driver.svh"
  `include "phy_ctrl_monitor.svh"
  `include "phy_ctrl_agent.svh"
  `include "phy_ctrl_seq.svh"

endpackage
