// File        : csi2rx_env_pkg.sv
// Description : Environment of the system testbench: DUT parameters, configuration, register
//               scoreboard and coverage, PPI monitor and checker, pixel reference model, stream
//               scoreboard, control model and interrupt checker, DMA model, memory scoreboard and
//               AXI4 checker, and env.
`timescale 1ns/1fs

package csi2rx_env_pkg;

  import uvm_pkg::*;
  `include "uvm_macros.svh"
  import clk_rst_pkg::*;
  import axil_pkg::*;
  import phy_ctrl_pkg::*;
  import csi2_tx_pkg::*;
  import axis_pkg::*;
  import axi4_pkg::*;
  import csi2rx_reg_pkg::*;

  `include "csi2rx_dut_cfg.svh"
  `include "csi2rx_env_cfg.svh"
  `include "csi2rx_evt.svh"
  `include "csi2rx_reg_cov.svh"
  `include "ppi_monitor.svh"
  `include "ppi_checker.svh"
  `include "csi2rx_pix.svh"
  `include "csi2rx_ref_model.svh"
  `include "csi2rx_stream_sb.svh"
  `include "csi2rx_dma_cap.svh"
  typedef class csi2rx_dma_model;
  `include "csi2rx_mem_sb.svh"
  `include "csi2rx_dma_model.svh"
  `include "csi2rx_axi_checker.svh"
  `include "csi2rx_ctrl_model.svh"
  `include "csi2rx_irq_checker.svh"
  `include "csi2rx_reg_sb.svh"
  `include "csi2rx_cov.svh"
  `include "csi2rx_env.svh"

endpackage
