// File        : csi2rx_test_pkg.sv
// Description : Tests of the system testbench. print_result() is called by tb_top at the end of
//               the simulation and prints "<test> PASS" or "<test> FAIL".
`timescale 1ns/1fs

package csi2rx_test_pkg;

  import uvm_pkg::*;
  `include "uvm_macros.svh"
  import clk_rst_pkg::*;
  import axil_pkg::*;
  import phy_ctrl_pkg::*;
  import csi2_tx_pkg::*;
  import axi4_pkg::*;
  import csi2rx_reg_pkg::*;
  import csi2rx_env_pkg::*;
  import csi2rx_seq_pkg::*;

  string test_name = "test";

  function automatic void print_result();
    uvm_report_server rs = uvm_report_server::get_server();
    int unsigned      n  = rs.get_severity_count(UVM_ERROR) + rs.get_severity_count(UVM_FATAL);
    $display("%s %s", test_name, (n == 0) ? "PASS" : "FAIL");
  endfunction

  `include "base_test.svh"
  `include "csr_test.svh"
  `include "bringup_test.svh"
  `include "ctrl_base_test.svh"
  `include "irq_test.svh"
  `include "short_pkt_test.svh"
  `include "capture_test.svh"
  `include "reset_test.svh"
  `include "sot_err_test.svh"
  `include "ecc_test.svh"
  `include "crc_wc_test.svh"
  `include "dt_vc_test.svh"
  `include "frame_sync_test.svh"
  `include "fnum_test.svh"
  `include "lane_cfg_test.svh"
  `include "drop_test.svh"
  `include "clock_test.svh"
  `include "dma_base_test.svh"
  `include "dma_test.svh"
  `include "metadata_test.svh"
  `include "dma_err_test.svh"
  `include "axi_err_test.svh"
  `include "dma_stop_test.svh"
  `include "dma_hdr_test.svh"
  `include "format_test.svh"
  `include "backpressure_test.svh"
  `include "stream_gate_test.svh"
  `include "fmtbridge_test.svh"
  `include "lane_test.svh"
  `include "rate_test.svh"
  `include "long_frame_test.svh"
  `include "phy_reinit_test.svh"
  `include "deskew_test.svh"
  `include "ulps_test.svh"
  `include "tpg_test.svh"
  `include "src_switch_test.svh"
  `include "random_test.svh"
  `include "param_test.svh"
  `include "selfcheck_test.svh"

endpackage
