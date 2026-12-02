// File        : ppi_glue.sv
// Description : Connection between the Synopsys-style PPI of the PHY model and the PPI of the DUT,
//               PHY mode only. Most signals pass one to one. The PHY has no init_done, which is
//               tied to 1, and one rxskewcalhs for all lanes, which reaches only the enabled
//               lanes. The ULPS flags come from the PHY core (the harness brings them out). The
//               PHY reset is active low.
`timescale 1ns/1fs

module ppi_glue (
  ppi_if             ppi,

  // PHY outputs
  input  wire        rxbyteclkhs,
  input  wire        rxclkactivehs,
  input  wire        rxulpsclknot,
  input  wire        stopstateclk,
  input  wire        ulpsactivenotclk,
  input  wire        rxskewcalhs,
  input  wire [7:0]  rxdatahs_0,
  input  wire [7:0]  rxdatahs_1,
  input  wire [7:0]  rxdatahs_2,
  input  wire [7:0]  rxdatahs_3,
  input  wire [3:0]  rxvalidhs,
  input  wire [3:0]  rxactivehs,
  input  wire [3:0]  rxsynchs,
  input  wire [3:0]  errsoths,
  input  wire [3:0]  errsotsynchs,
  input  wire [3:0]  stopstatedata,
  input  wire [3:0]  ulpsactivenot,
  input  wire [3:0]  rxclkesc,
  input  wire [3:0]  rxvalidesc,
  input  wire [3:0]  rxlpdtesc,
  input  wire [3:0]  rxulpsesc,
  input  wire [3:0]  erresc,
  input  wire [3:0]  errsyncesc,
  input  wire [3:0]  errcontrol,
  input  wire [7:0]  rxdataesc_0,
  input  wire [7:0]  rxdataesc_1,
  input  wire [7:0]  rxdataesc_2,
  input  wire [7:0]  rxdataesc_3,
  input  wire [3:0]  rxtriggeresc_0,
  input  wire [3:0]  rxtriggeresc_1,
  input  wire [3:0]  rxtriggeresc_2,
  input  wire [3:0]  rxtriggeresc_3,

  // PHY inputs
  output wire        rstz,
  output wire        enableclk,
  output wire [3:0]  enable,
  output wire [3:0]  forcerxmode
);

  // ------------------------------------------------------------------------------------------
  // PHY to DUT
  // ------------------------------------------------------------------------------------------

  assign ppi.rxbyteclkhs      = rxbyteclkhs;
  assign ppi.cl_stopstate     = stopstateclk;
  assign ppi.cl_rxclkactivehs = rxclkactivehs;
  assign ppi.cl_ulpsclknot    = rxulpsclknot;
  assign ppi.cl_ulpsactivenot = ulpsactivenotclk;
  assign ppi.init_done        = 1'b1;

  assign ppi.rxdatahs      = {rxdatahs_3, rxdatahs_2, rxdatahs_1, rxdatahs_0};
  assign ppi.rxvalidhs     = rxvalidhs;
  assign ppi.rxactivehs    = rxactivehs;
  assign ppi.rxsynchs      = rxsynchs;
  assign ppi.errsoths      = errsoths;
  assign ppi.errsotsynchs  = errsotsynchs;
  assign ppi.stopstate     = stopstatedata;
  assign ppi.ulpsactivenot = ulpsactivenot;
  assign ppi.rxskewcalhs   = {4{rxskewcalhs}} & ppi.dl_enable;

  assign ppi.rxclkesc      = rxclkesc;
  assign ppi.rxvalidesc    = rxvalidesc;
  assign ppi.rxlpdtesc     = rxlpdtesc;
  assign ppi.rxulpsesc     = rxulpsesc;
  assign ppi.erresc        = erresc;
  assign ppi.errsyncesc    = errsyncesc;
  assign ppi.errcontrol    = errcontrol;
  assign ppi.rxdataesc     = {rxdataesc_3, rxdataesc_2, rxdataesc_1, rxdataesc_0};
  assign ppi.rxtriggeresc  = {rxtriggeresc_3, rxtriggeresc_2, rxtriggeresc_1, rxtriggeresc_0};

  // ------------------------------------------------------------------------------------------
  // DUT to PHY
  // ------------------------------------------------------------------------------------------

  assign rstz        = ~ppi.phy_core_rst;
  assign enableclk   = ppi.cl_enable;
  assign enable      = ppi.dl_enable;
  assign forcerxmode = ppi.forcerxmode;

endmodule
