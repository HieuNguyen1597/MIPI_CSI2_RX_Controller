// File        : csi2_tx_pkg.sv
// Description : csi2_tx agent: the image sensor side of the link. Packets are built with ECC and
//               CRC and split over the lanes. In PHY mode the pad driver drives the lane pads of
//               the PHY harness with D-PHY line states; in PPI mode the PPI driver drives the PPI
//               of the DUT as the PHY does. The clock lane is continuous while in High-Speed mode.
`timescale 1ns/1fs

package csi2_tx_pkg;

  import uvm_pkg::*;
  `include "uvm_macros.svh"

  typedef enum {CSI2_TX_CLK_HS, CSI2_TX_CLK_LP, CSI2_TX_PKT, CSI2_TX_DESKEW} csi2_tx_kind_e;

  // Pad drive kinds, as decoded by the harness.
  localparam logic [1:0] PAD_DRV_LP = 2'd1;
  localparam logic [1:0] PAD_DRV_HS = 2'd2;

  `include "csi2_pkt.svh"
  `include "csi2_tx_cfg.svh"
  `include "csi2_tx_item.svh"
  `include "csi2_tx_pad_driver.svh"
  `include "csi2_tx_ppi_driver.svh"
  `include "csi2_tx_agent.svh"
  `include "csi2_tx_seq.svh"

endpackage
