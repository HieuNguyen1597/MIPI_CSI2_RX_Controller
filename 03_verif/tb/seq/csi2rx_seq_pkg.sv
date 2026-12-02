// File        : csi2rx_seq_pkg.sv
// Description : Virtual sequences of the system testbench. They run the software sequences of
//               MAS chapter 9 through the register model and start the agent sequences.
`timescale 1ns/1fs

package csi2rx_seq_pkg;

  import uvm_pkg::*;
  `include "uvm_macros.svh"
  import csi2_tx_pkg::*;
  import csi2rx_reg_pkg::*;
  import csi2rx_env_pkg::*;
  import axi4_pkg::*;

  `include "csi2rx_base_vseq.svh"
  `include "csi2rx_bringup_vseq.svh"
  `include "csi2rx_isr_vseq.svh"
  `include "csi2rx_dma_vseq.svh"

endpackage
