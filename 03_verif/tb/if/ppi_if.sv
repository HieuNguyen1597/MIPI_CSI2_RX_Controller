// File        : ppi_if.sv
// Description : PPI of the DUT with lanes 0 to 3 as on its ports; vectors carry lane x at bit x.
//               PPI mode: driven by the PPI driver, starting from the idle state of a PHY that has
//               not started (no Stop State, no ULPS, init_done high). PHY mode: every PHY-to-DUT
//               signal is assigned by ppi_glue, so the variables have no initial value.
`timescale 1ns/1fs

interface ppi_if;

`ifndef CSI2RX_PHY_MODE
  // PHY to DUT
  logic             rxbyteclkhs      = 1'b0;
  logic             cl_stopstate     = 1'b0;
  logic             cl_ulpsactivenot = 1'b1;
  logic             cl_rxclkactivehs = 1'b0;
  logic             cl_ulpsclknot    = 1'b1;
  logic [3:0]       stopstate        = '0;
  logic [3:0]       ulpsactivenot    = '1;
  logic [3:0][7:0]  rxdatahs         = '0;
  logic [3:0]       rxvalidhs        = '0;
  logic [3:0]       rxactivehs       = '0;
  logic [3:0]       rxsynchs         = '0;
  logic [3:0]       rxskewcalhs      = '0;
  logic [3:0]       errsoths         = '0;
  logic [3:0]       errsotsynchs     = '0;
  logic [3:0]       rxclkesc         = '0;
  logic [3:0]       rxlpdtesc        = '0;
  logic [3:0]       rxulpsesc        = '0;
  logic [3:0][3:0]  rxtriggeresc     = '0;
  logic [3:0][7:0]  rxdataesc        = '0;
  logic [3:0]       rxvalidesc       = '0;
  logic [3:0]       erresc           = '0;
  logic [3:0]       errsyncesc       = '0;
  logic [3:0]       errcontrol       = '0;
  logic             init_done        = 1'b1;
`else
  logic             rxbyteclkhs;
  logic             cl_stopstate;
  logic             cl_ulpsactivenot;
  logic             cl_rxclkactivehs;
  logic             cl_ulpsclknot;
  logic [3:0]       stopstate;
  logic [3:0]       ulpsactivenot;
  logic [3:0][7:0]  rxdatahs;
  logic [3:0]       rxvalidhs;
  logic [3:0]       rxactivehs;
  logic [3:0]       rxsynchs;
  logic [3:0]       rxskewcalhs;
  logic [3:0]       errsoths;
  logic [3:0]       errsotsynchs;
  logic [3:0]       rxclkesc;
  logic [3:0]       rxlpdtesc;
  logic [3:0]       rxulpsesc;
  logic [3:0][3:0]  rxtriggeresc;
  logic [3:0][7:0]  rxdataesc;
  logic [3:0]       rxvalidesc;
  logic [3:0]       erresc;
  logic [3:0]       errsyncesc;
  logic [3:0]       errcontrol;
  logic             init_done;
`endif

  // DUT to PHY
  logic             cl_enable;
  logic [3:0]       dl_enable;
  logic [3:0]       forcerxmode;
  logic             phy_core_rst;

endinterface
