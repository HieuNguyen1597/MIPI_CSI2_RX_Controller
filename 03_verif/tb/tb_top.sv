// File        : tb_top.sv
// Description : Top of the system testbench: m_fpt_csi2rx_wrap and the interfaces of its ports.
//               PPI mode: the PPI driver drives ppi_if. PHY mode (CSI2RX_PHY_MODE defined): the
//               PHY harness is instantiated as well, with its pads in phy_pad_if, its SoC-side
//               inputs in phy_ctrl_if, and ppi_glue between its PPI and ppi_if.
//               The parameters are those of the DUT with the same defaults; the Makefile overrides
//               them per configuration and the tests read them from csi2rx_dut_cfg.
//               csi2rx_tap_if carries the signals between Blocks No. 11 and No. 14 inside the
//               core, the claims and status of the DMA, and the presets of its counters and
//               timestamp.
`timescale 1ns/1fs

module tb_top;

  import uvm_pkg::*;
  import csi2rx_env_pkg::*;
  import csi2rx_test_pkg::*;
  import axi4_pkg::axi4_vif_t;

  parameter logic [31:0] PARA_MAX_LANES            = 32'd2;
  parameter logic [31:0] PARA_SKEW_DEPTH           = 32'd8;
  parameter logic [31:0] PARA_FIFO_AF_MARGIN       = 32'd2;
  parameter logic [31:0] PARA_ASYNC_FIFO_DEPTH     = 32'd16;
  parameter logic [31:0] PARA_SP_FIFO_DEPTH        = 32'd8;
  parameter logic [31:0] PARA_ECC_LATENCY          = 32'd1;
  parameter logic [31:0] PARA_LINE_BUFFER_DEPTH    = 32'd2048;
  parameter logic [31:0] PARA_FULL_WATERMARK       = 32'd1740;
  parameter logic [31:0] PARA_STREAM_FIFO_DEPTH    = 32'd16;
  parameter logic [31:0] PARA_DMA_FIFO_DEPTH       = 32'd8;
  parameter logic [31:0] PARA_TS_INCR              = 32'h0400_0000;
  parameter logic [31:0] PARA_N_EXTRACT            = 32'd2;
  parameter logic [31:0] PARA_META_FIFO_DEPTH      = 32'd16;
  parameter logic [31:0] PARA_SYNC_STAGES          = 32'd2;
  parameter logic [31:0] PARA_RST_TAIL             = 32'd256;
  parameter logic [31:0] PARA_AXIS_FIFO_DEPTH      = 32'd16;
  parameter logic [31:0] PARA_AXI_DATA_WIDTH       = 32'd64;
  parameter logic [31:0] PARA_AXI_ADDR_WIDTH       = 32'd32;
  parameter logic [31:0] PARA_AXI_ID_WIDTH         = 32'd2;
  parameter logic [31:0] PARA_MAX_BURST_BEATS      = 32'd256;
  parameter logic [31:0] PARA_MAX_OUTSTANDING      = 32'd8;
  parameter logic [31:0] PARA_RAW_FIFO_DEPTH       = 32'd512;
  parameter logic [31:0] PARA_META_DATA_FIFO_DEPTH = 32'd64;
  parameter logic [31:0] PARA_CMD_FIFO_DEPTH       = 32'd16;
  parameter logic [31:0] PARA_META_MAX_BURST_BEATS = 32'd32;
  parameter logic [31:0] PARA_ASYNC_MM_CLK         = 32'd1;
  parameter logic [31:0] PARA_PHY_RST_CYCLES       = 32'd40;
  parameter logic [31:0] PARA_IRQ_CLR_TIMEOUT      = 32'd16;

  // ------------------------------------------------------------------------------------------
  // Interfaces
  // ------------------------------------------------------------------------------------------

  clk_rst_if crst ();
  ppi_if     ppi ();

  // mm_aclk is sys_clk when the DUT is built with one clock for both.
  wire mm_aclk = (PARA_ASYNC_MM_CLK != 32'd0) ? crst.mm_aclk : crst.sys_clk;

  axil_if axil (.aclk(crst.lite_aclk), .aresetn(crst.lite_aresetn));
  axis_if axis (.aclk(crst.axis_aclk), .aresetn(crst.axis_aresetn));

  irq_if  irq  (.clk(crst.sys_clk));
  csi2rx_tap_if tap (.clk(crst.sys_clk));

  axi4_if #(
    .ADDR_W (int'(PARA_AXI_ADDR_WIDTH)),
    .DATA_W (int'(PARA_AXI_DATA_WIDTH)),
    .ID_W   (int'(PARA_AXI_ID_WIDTH))
  ) axi (.aclk(mm_aclk), .aresetn(crst.resetn));

  // The axi4 agent is compiled for the widths given by AXI4_DATA_WIDTH, AXI4_ADDR_WIDTH and
  // AXI4_ID_WIDTH, which the Makefile defines from the AXI parameters of the build.
  if (int'(PARA_AXI_DATA_WIDTH) != axi4_pkg::AXI4_DATA_W ||
      int'(PARA_AXI_ADDR_WIDTH) != axi4_pkg::AXI4_ADDR_W ||
      int'(PARA_AXI_ID_WIDTH) != axi4_pkg::AXI4_ID_W) begin : gen_axi4_width_check
    $error("axi4 agent widths differ from the AXI parameters: define AXI4_*_WIDTH to match");
  end

  // ------------------------------------------------------------------------------------------
  // DUT
  // ------------------------------------------------------------------------------------------

  m_fpt_csi2rx_wrap #(
    .PARA_MAX_LANES            (PARA_MAX_LANES),
    .PARA_SKEW_DEPTH           (PARA_SKEW_DEPTH),
    .PARA_FIFO_AF_MARGIN       (PARA_FIFO_AF_MARGIN),
    .PARA_ASYNC_FIFO_DEPTH     (PARA_ASYNC_FIFO_DEPTH),
    .PARA_SP_FIFO_DEPTH        (PARA_SP_FIFO_DEPTH),
    .PARA_ECC_LATENCY          (PARA_ECC_LATENCY),
    .PARA_LINE_BUFFER_DEPTH    (PARA_LINE_BUFFER_DEPTH),
    .PARA_FULL_WATERMARK       (PARA_FULL_WATERMARK),
    .PARA_STREAM_FIFO_DEPTH    (PARA_STREAM_FIFO_DEPTH),
    .PARA_DMA_FIFO_DEPTH       (PARA_DMA_FIFO_DEPTH),
    .PARA_TS_INCR              (PARA_TS_INCR),
    .PARA_N_EXTRACT            (PARA_N_EXTRACT),
    .PARA_META_FIFO_DEPTH      (PARA_META_FIFO_DEPTH),
    .PARA_SYNC_STAGES          (PARA_SYNC_STAGES),
    .PARA_RST_TAIL             (PARA_RST_TAIL),
    .PARA_AXIS_FIFO_DEPTH      (PARA_AXIS_FIFO_DEPTH),
    .PARA_AXI_DATA_WIDTH       (PARA_AXI_DATA_WIDTH),
    .PARA_AXI_ADDR_WIDTH       (PARA_AXI_ADDR_WIDTH),
    .PARA_AXI_ID_WIDTH         (PARA_AXI_ID_WIDTH),
    .PARA_MAX_BURST_BEATS      (PARA_MAX_BURST_BEATS),
    .PARA_MAX_OUTSTANDING      (PARA_MAX_OUTSTANDING),
    .PARA_RAW_FIFO_DEPTH       (PARA_RAW_FIFO_DEPTH),
    .PARA_META_DATA_FIFO_DEPTH (PARA_META_DATA_FIFO_DEPTH),
    .PARA_CMD_FIFO_DEPTH       (PARA_CMD_FIFO_DEPTH),
    .PARA_META_MAX_BURST_BEATS (PARA_META_MAX_BURST_BEATS),
    .PARA_ASYNC_MM_CLK         (PARA_ASYNC_MM_CLK),
    .PARA_PHY_RST_CYCLES       (PARA_PHY_RST_CYCLES),
    .PARA_IRQ_CLR_TIMEOUT      (PARA_IRQ_CLR_TIMEOUT)
  ) u_dut (
    .i_csi2rx_rxbyteclkhs      (ppi.rxbyteclkhs),
    .i_csi2rx_sys_clk          (crst.sys_clk),
    .i_csi2rx_mm_aclk          (mm_aclk),
    .i_csi2rx_lite_aclk        (crst.lite_aclk),
    .i_csi2rx_axis_aclk        (crst.axis_aclk),
    .i_csi2rx_reset_n          (crst.resetn),
    .i_csi2rx_lite_areset_n    (crst.lite_aresetn),

    .i_csi2rx_cl_stopstate     (ppi.cl_stopstate),
    .i_csi2rx_stopstate_0      (ppi.stopstate[0]),
    .i_csi2rx_stopstate_1      (ppi.stopstate[1]),
    .i_csi2rx_stopstate_2      (ppi.stopstate[2]),
    .i_csi2rx_stopstate_3      (ppi.stopstate[3]),
    .i_csi2rx_cl_ulpsactivenot (ppi.cl_ulpsactivenot),
    .i_csi2rx_ulpsactivenot_0  (ppi.ulpsactivenot[0]),
    .i_csi2rx_ulpsactivenot_1  (ppi.ulpsactivenot[1]),
    .i_csi2rx_ulpsactivenot_2  (ppi.ulpsactivenot[2]),
    .i_csi2rx_ulpsactivenot_3  (ppi.ulpsactivenot[3]),
    .i_csi2rx_cl_rxclkactivehs (ppi.cl_rxclkactivehs),
    .i_csi2rx_cl_ulpsclknot    (ppi.cl_ulpsclknot),
    .i_csi2rx_rxdatahs_0       (ppi.rxdatahs[0]),
    .i_csi2rx_rxdatahs_1       (ppi.rxdatahs[1]),
    .i_csi2rx_rxdatahs_2       (ppi.rxdatahs[2]),
    .i_csi2rx_rxdatahs_3       (ppi.rxdatahs[3]),
    .i_csi2rx_rxvalidhs_0      (ppi.rxvalidhs[0]),
    .i_csi2rx_rxvalidhs_1      (ppi.rxvalidhs[1]),
    .i_csi2rx_rxvalidhs_2      (ppi.rxvalidhs[2]),
    .i_csi2rx_rxvalidhs_3      (ppi.rxvalidhs[3]),
    .i_csi2rx_rxactivehs_0     (ppi.rxactivehs[0]),
    .i_csi2rx_rxactivehs_1     (ppi.rxactivehs[1]),
    .i_csi2rx_rxactivehs_2     (ppi.rxactivehs[2]),
    .i_csi2rx_rxactivehs_3     (ppi.rxactivehs[3]),
    .i_csi2rx_rxsynchs_0       (ppi.rxsynchs[0]),
    .i_csi2rx_rxsynchs_1       (ppi.rxsynchs[1]),
    .i_csi2rx_rxsynchs_2       (ppi.rxsynchs[2]),
    .i_csi2rx_rxsynchs_3       (ppi.rxsynchs[3]),
    .i_csi2rx_rxskewcalhs_0    (ppi.rxskewcalhs[0]),
    .i_csi2rx_rxskewcalhs_1    (ppi.rxskewcalhs[1]),
    .i_csi2rx_rxskewcalhs_2    (ppi.rxskewcalhs[2]),
    .i_csi2rx_rxskewcalhs_3    (ppi.rxskewcalhs[3]),
    .i_csi2rx_rxclkesc_0       (ppi.rxclkesc[0]),
    .i_csi2rx_rxclkesc_1       (ppi.rxclkesc[1]),
    .i_csi2rx_rxclkesc_2       (ppi.rxclkesc[2]),
    .i_csi2rx_rxclkesc_3       (ppi.rxclkesc[3]),
    .i_csi2rx_rxlpdtesc_0      (ppi.rxlpdtesc[0]),
    .i_csi2rx_rxlpdtesc_1      (ppi.rxlpdtesc[1]),
    .i_csi2rx_rxlpdtesc_2      (ppi.rxlpdtesc[2]),
    .i_csi2rx_rxlpdtesc_3      (ppi.rxlpdtesc[3]),
    .i_csi2rx_rxulpsesc_0      (ppi.rxulpsesc[0]),
    .i_csi2rx_rxulpsesc_1      (ppi.rxulpsesc[1]),
    .i_csi2rx_rxulpsesc_2      (ppi.rxulpsesc[2]),
    .i_csi2rx_rxulpsesc_3      (ppi.rxulpsesc[3]),
    .i_csi2rx_rxtriggeresc_0   (ppi.rxtriggeresc[0]),
    .i_csi2rx_rxtriggeresc_1   (ppi.rxtriggeresc[1]),
    .i_csi2rx_rxtriggeresc_2   (ppi.rxtriggeresc[2]),
    .i_csi2rx_rxtriggeresc_3   (ppi.rxtriggeresc[3]),
    .i_csi2rx_rxdataesc_0      (ppi.rxdataesc[0]),
    .i_csi2rx_rxdataesc_1      (ppi.rxdataesc[1]),
    .i_csi2rx_rxdataesc_2      (ppi.rxdataesc[2]),
    .i_csi2rx_rxdataesc_3      (ppi.rxdataesc[3]),
    .i_csi2rx_rxvalidesc_0     (ppi.rxvalidesc[0]),
    .i_csi2rx_rxvalidesc_1     (ppi.rxvalidesc[1]),
    .i_csi2rx_rxvalidesc_2     (ppi.rxvalidesc[2]),
    .i_csi2rx_rxvalidesc_3     (ppi.rxvalidesc[3]),
    .i_csi2rx_errsoths_0       (ppi.errsoths[0]),
    .i_csi2rx_errsoths_1       (ppi.errsoths[1]),
    .i_csi2rx_errsoths_2       (ppi.errsoths[2]),
    .i_csi2rx_errsoths_3       (ppi.errsoths[3]),
    .i_csi2rx_errsotsynchs_0   (ppi.errsotsynchs[0]),
    .i_csi2rx_errsotsynchs_1   (ppi.errsotsynchs[1]),
    .i_csi2rx_errsotsynchs_2   (ppi.errsotsynchs[2]),
    .i_csi2rx_errsotsynchs_3   (ppi.errsotsynchs[3]),
    .i_csi2rx_erresc_0         (ppi.erresc[0]),
    .i_csi2rx_erresc_1         (ppi.erresc[1]),
    .i_csi2rx_erresc_2         (ppi.erresc[2]),
    .i_csi2rx_erresc_3         (ppi.erresc[3]),
    .i_csi2rx_errsyncesc_0     (ppi.errsyncesc[0]),
    .i_csi2rx_errsyncesc_1     (ppi.errsyncesc[1]),
    .i_csi2rx_errsyncesc_2     (ppi.errsyncesc[2]),
    .i_csi2rx_errsyncesc_3     (ppi.errsyncesc[3]),
    .i_csi2rx_errcontrol_0     (ppi.errcontrol[0]),
    .i_csi2rx_errcontrol_1     (ppi.errcontrol[1]),
    .i_csi2rx_errcontrol_2     (ppi.errcontrol[2]),
    .i_csi2rx_errcontrol_3     (ppi.errcontrol[3]),
    .i_csi2rx_init_done        (ppi.init_done),

    .o_csi2rx_cl_enable        (ppi.cl_enable),
    .o_csi2rx_dl_enable_0      (ppi.dl_enable[0]),
    .o_csi2rx_dl_enable_1      (ppi.dl_enable[1]),
    .o_csi2rx_dl_enable_2      (ppi.dl_enable[2]),
    .o_csi2rx_dl_enable_3      (ppi.dl_enable[3]),
    .o_csi2rx_forcerxmode_0    (ppi.forcerxmode[0]),
    .o_csi2rx_forcerxmode_1    (ppi.forcerxmode[1]),
    .o_csi2rx_forcerxmode_2    (ppi.forcerxmode[2]),
    .o_csi2rx_forcerxmode_3    (ppi.forcerxmode[3]),
    .o_csi2rx_phy_core_rst     (ppi.phy_core_rst),

    .o_csi2rx_axis_tdata       (axis.tdata),
    .o_csi2rx_axis_tvalid      (axis.tvalid),
    .i_csi2rx_axis_tready      (axis.tready),
    .o_csi2rx_axis_tlast       (axis.tlast),
    .o_csi2rx_axis_tuser       (axis.tuser),
    .o_csi2rx_axis_tid         (axis.tid),
    .o_csi2rx_axis_tkeep       (axis.tkeep),

    .o_csi2rx_axi_awaddr       (axi.awaddr),
    .o_csi2rx_axi_awid         (axi.awid),
    .o_csi2rx_axi_awlen        (axi.awlen),
    .o_csi2rx_axi_awburst      (axi.awburst),
    .o_csi2rx_axi_awlock       (axi.awlock),
    .o_csi2rx_axi_awsize       (axi.awsize),
    .o_csi2rx_axi_awcache      (axi.awcache),
    .o_csi2rx_axi_awprot       (axi.awprot),
    .o_csi2rx_axi_awqos        (axi.awqos),
    .i_csi2rx_axi_awready      (axi.awready),
    .o_csi2rx_axi_awvalid      (axi.awvalid),
    .o_csi2rx_axi_wdata        (axi.wdata),
    .o_csi2rx_axi_wlast        (axi.wlast),
    .o_csi2rx_axi_wstrb        (axi.wstrb),
    .i_csi2rx_axi_wready       (axi.wready),
    .o_csi2rx_axi_wvalid       (axi.wvalid),
    .i_csi2rx_axi_bid          (axi.bid),
    .i_csi2rx_axi_bresp        (axi.bresp),
    .i_csi2rx_axi_bvalid       (axi.bvalid),
    .o_csi2rx_axi_bready       (axi.bready),

    .i_csi2rx_axil_awaddr      (axil.awaddr),
    .i_csi2rx_axil_awprot      (axil.awprot),
    .i_csi2rx_axil_awvalid     (axil.awvalid),
    .o_csi2rx_axil_awready     (axil.awready),
    .i_csi2rx_axil_wdata       (axil.wdata),
    .i_csi2rx_axil_wstrb       (axil.wstrb),
    .i_csi2rx_axil_wvalid      (axil.wvalid),
    .o_csi2rx_axil_wready      (axil.wready),
    .i_csi2rx_axil_bready      (axil.bready),
    .o_csi2rx_axil_bresp       (axil.bresp),
    .o_csi2rx_axil_bvalid      (axil.bvalid),
    .i_csi2rx_axil_araddr      (axil.araddr),
    .i_csi2rx_axil_arprot      (axil.arprot),
    .i_csi2rx_axil_arvalid     (axil.arvalid),
    .o_csi2rx_axil_arready     (axil.arready),
    .i_csi2rx_axil_rready      (axil.rready),
    .o_csi2rx_axil_rdata       (axil.rdata),
    .o_csi2rx_axil_rresp       (axil.rresp),
    .o_csi2rx_axil_rvalid      (axil.rvalid),

    .o_csi2rx_int_irq          (irq.irq)
  );

  // ------------------------------------------------------------------------------------------
  // Signals inside the core
  // ------------------------------------------------------------------------------------------

  assign tap.irq_status          = u_dut.u_csi2rx_core_0.w_b11_irq_status;
  assign tap.error_capture       = u_dut.u_csi2rx_core_0.w_b11_error_capture;
  assign tap.ecc_err_cnt         = u_dut.u_csi2rx_core_0.w_b11_ecc_err_cnt;
  assign tap.crc_err_cnt         = u_dut.u_csi2rx_core_0.w_b11_crc_err_cnt;
  assign tap.frame_drop_cnt      = u_dut.u_csi2rx_core_0.w_b11_frame_drop_cnt;
  assign tap.lane_abort_cnt      = u_dut.u_csi2rx_core_0.w_b11_lane_abort_cnt;
  assign tap.packet_cnt          = u_dut.u_csi2rx_core_0.w_b11_packet_cnt;
  assign tap.linebuf_ovf_sticky  = u_dut.u_csi2rx_core_0.w_b11_linebuf_ovf_sticky;
  assign tap.sp_fifo_ovf_sticky  = u_dut.u_csi2rx_core_0.w_b11_sp_fifo_ovf_sticky;
  assign tap.dma_ovf_sticky      = u_dut.u_csi2rx_core_0.w_b11_dma_ovf_sticky;
  assign tap.global_irq_enable   = u_dut.u_csi2rx_core_0.w_b14_global_irq_enable;
  assign tap.irq_enable_mask     = u_dut.u_csi2rx_core_0.w_b14_irq_enable_mask;
  assign tap.irq_clear_strobe    = u_dut.u_csi2rx_core_0.w_b14_irq_clear_strobe;
  assign tap.soft_reset          = u_dut.u_csi2rx_core_0.w_b14_soft_reset_sys;
  assign tap.phy_rst_in_progress = u_dut.u_csi2rx_core_0.w_b14_phy_rst_in_progress;
  assign tap.sys_resetn          = u_dut.u_csi2rx_core_0.w_sys_resetn;
  assign tap.gsp_data            = u_dut.u_csi2rx_core_0.w_b03_gsp_data;
  assign tap.gsp_pop             = u_dut.u_csi2rx_core_0.w_b14_gsp_pop;
  assign tap.frame_count         = u_dut.u_csi2rx_core_0.w_b09_frame_count;
  assign tap.timestamp           = u_dut.u_csi2rx_core_0.w_b09_timestamp;
  assign tap.frame_id_buf0       = u_dut.u_csi2rx_core_0.w_b09_frame_id_buf0;
  assign tap.frame_id_buf1       = u_dut.u_csi2rx_core_0.w_b09_frame_id_buf1;
  assign tap.meta_overflow       = u_dut.u_csi2rx_core_0.w_b09_meta_overflow;
  assign tap.dma_buf_claim       = u_dut.u_csi2rx_core_0.w_b13_dma_buf_claim;
  assign tap.dma_buf_index       = u_dut.u_csi2rx_core_0.w_b13_dma_buf_index;
  assign tap.dma_drop            = u_dut.u_csi2rx_core_0.w_b13_dma_drop;
  assign tap.dma_busy            = u_dut.u_csi2rx_core_0.w_b13_dma_busy;
  assign tap.active_buffer       = u_dut.u_csi2rx_core_0.w_b13_active_buffer;
  assign tap.buf0_state          = u_dut.u_csi2rx_core_0.w_b13_buf0_state;
  assign tap.buf1_state          = u_dut.u_csi2rx_core_0.w_b13_buf1_state;
  assign tap.buf0_last_valid_line = u_dut.u_csi2rx_core_0.w_b13_buf0_last_valid_line;
  assign tap.buf1_last_valid_line = u_dut.u_csi2rx_core_0.w_b13_buf1_last_valid_line;
  assign tap.axi_fault_awid      = u_dut.u_csi2rx_core_0.w_b13_axi_fault_awid;
  assign tap.axi_fault_resp      = u_dut.u_csi2rx_core_0.w_b13_axi_fault_resp;
  assign tap.axi_fault_awaddr    = u_dut.u_csi2rx_core_0.w_b13_axi_fault_awaddr;
  assign tap.bresp_slverr_count  = u_dut.u_csi2rx_core_0.w_b13_bresp_slverr_count;
  assign tap.bresp_decerr_count  = u_dut.u_csi2rx_core_0.w_b13_bresp_decerr_count;
  assign tap.linebuffer_full     = u_dut.u_csi2rx_core_0.w_b07_linebuffer_full;
  assign tap.linebuf_fill        = 16'(u_dut.u_csi2rx_core_0.w_b07_linebuf_fill);
  assign tap.fb_overflow         = u_dut.u_csi2rx_core_0.w_b08_fb_overflow;
  assign tap.active_sel          = u_dut.u_csi2rx_core_0.w_b06_active_sel;
  assign tap.tpg_fs              = u_dut.u_csi2rx_core_0.w_b05_tpg_fs;
  assign tap.tpg_fe              = u_dut.u_csi2rx_core_0.w_b05_tpg_fe;
  assign tap.tpg_fvc             = u_dut.u_csi2rx_core_0.w_b05_tpg_fvc;

  // Order at the input of TPG Mux of fc_fe and the end of the last line of the sensor frame,
  // which the MAS leaves open: fc_fe in the cycle of the line end, after it, or while a line
  // is still being delivered. Covered, not checked.
  wire fe_pulse = u_dut.u_csi2rx_core_0.w_b03_fc_fe && !u_dut.u_csi2rx_core_0.w_b06_active_sel;
  wire px_beat  = u_dut.u_csi2rx_core_0.w_b04_px_valid;
  wire px_eol   = u_dut.u_csi2rx_core_0.w_b04_px_eol;
  logic line_open;

  always_ff @(posedge crst.sys_clk or negedge tap.sys_resetn)
    if (!tap.sys_resetn)        line_open <= 1'b0;
    else if (px_beat && px_eol) line_open <= 1'b0;
    else if (px_beat)           line_open <= 1'b1;

  cov_fe_with_eol: cover property (@(posedge crst.sys_clk) fe_pulse && px_beat && px_eol);
  cov_fe_after_eol: cover property (@(posedge crst.sys_clk)
                                    fe_pulse && !line_open && !(px_beat && px_eol));
  cov_fe_in_line: cover property (@(posedge crst.sys_clk)
                                  fe_pulse && line_open && !(px_beat && px_eol));

  // A preset is forced from one falling edge of sys_clk to the next, so the register takes the
  // value at the rising edge in between and counts on from it after the release. The
  // fb_overflow preset is a one-cycle pulse of the overflow report of Format Bridge.
  initial begin
    logic [63:0] v;
    forever begin
      wait (tap.preset_n != tap.preset_done);
      v = tap.preset_val;
      @(negedge crst.sys_clk);
      case (tap.preset_id)
        CSI2RX_PRESET_ECC_1BIT:
          force u_dut.u_csi2rx_core_0.u_irq_aggregator_0.reg_ecc_1bit_count = v[15:0];
        CSI2RX_PRESET_ECC_2BIT:
          force u_dut.u_csi2rx_core_0.u_irq_aggregator_0.reg_ecc_2bit_count = v[15:0];
        CSI2RX_PRESET_CRC:
          force u_dut.u_csi2rx_core_0.u_irq_aggregator_0.reg_crc_error_count = v[31:0];
        CSI2RX_PRESET_FRAME_DROP:
          force u_dut.u_csi2rx_core_0.u_irq_aggregator_0.reg_frame_drop_count = v[31:0];
        CSI2RX_PRESET_LANE_ABORT:
          force u_dut.u_csi2rx_core_0.u_irq_aggregator_0.reg_lane_abort_count = v[15:0];
        CSI2RX_PRESET_PACKET:
          force u_dut.u_csi2rx_core_0.u_irq_aggregator_0.reg_packet_count = v[31:0];
        CSI2RX_PRESET_SLVERR:
          force u_dut.u_csi2rx_core_0.u_dma_0.reg_bresp_slverr_count = v[15:0];
        CSI2RX_PRESET_DECERR:
          force u_dut.u_csi2rx_core_0.u_dma_0.reg_bresp_decerr_count = v[15:0];
        CSI2RX_PRESET_FB_OVERFLOW:
          force u_dut.u_csi2rx_core_0.w_b08_fb_overflow = 1'b1;
        default:
          force u_dut.u_csi2rx_core_0.u_frame_context_metadata_0.reg_ts_cnt = {v, 24'd0};
      endcase
      @(negedge crst.sys_clk);
      case (tap.preset_id)
        CSI2RX_PRESET_ECC_1BIT:
          release u_dut.u_csi2rx_core_0.u_irq_aggregator_0.reg_ecc_1bit_count;
        CSI2RX_PRESET_ECC_2BIT:
          release u_dut.u_csi2rx_core_0.u_irq_aggregator_0.reg_ecc_2bit_count;
        CSI2RX_PRESET_CRC:
          release u_dut.u_csi2rx_core_0.u_irq_aggregator_0.reg_crc_error_count;
        CSI2RX_PRESET_FRAME_DROP:
          release u_dut.u_csi2rx_core_0.u_irq_aggregator_0.reg_frame_drop_count;
        CSI2RX_PRESET_LANE_ABORT:
          release u_dut.u_csi2rx_core_0.u_irq_aggregator_0.reg_lane_abort_count;
        CSI2RX_PRESET_PACKET:
          release u_dut.u_csi2rx_core_0.u_irq_aggregator_0.reg_packet_count;
        CSI2RX_PRESET_SLVERR:
          release u_dut.u_csi2rx_core_0.u_dma_0.reg_bresp_slverr_count;
        CSI2RX_PRESET_DECERR:
          release u_dut.u_csi2rx_core_0.u_dma_0.reg_bresp_decerr_count;
        CSI2RX_PRESET_FB_OVERFLOW:
          release u_dut.u_csi2rx_core_0.w_b08_fb_overflow;
        default:
          release u_dut.u_csi2rx_core_0.u_frame_context_metadata_0.reg_ts_cnt;
      endcase
      tap.preset_done = tap.preset_n;
    end
  end

`ifdef CSI2RX_PHY_MODE
  // ------------------------------------------------------------------------------------------
  // PHY model
  // ------------------------------------------------------------------------------------------

  phy_pad_if  pad ();
  phy_ctrl_if phyc ();

  // DUT-side inputs of the PHY, from ppi_glue.
  wire        phy_rstz, phy_enableclk;
  wire [3:0]  phy_enable, phy_forcerxmode;

  // PHY outputs; the vectors carry one bit per lane.
  wire        phy_rxbyteclkhs, phy_rxclkactivehs, phy_rxulpsclknot, phy_stopstateclk;
  wire        phy_ulpsactivenotclk, phy_rxskewcalhs;
  wire [7:0]  phy_rxdatahs_0, phy_rxdatahs_1, phy_rxdatahs_2, phy_rxdatahs_3;
  wire [3:0]  phy_rxvalidhs, phy_rxactivehs, phy_rxsynchs, phy_errsoths, phy_errsotsynchs;
  wire [3:0]  phy_stopstatedata, phy_ulpsactivenot;
  wire [3:0]  phy_rxclkesc, phy_rxvalidesc, phy_rxlpdtesc, phy_rxulpsesc;
  wire [3:0]  phy_erresc, phy_errsyncesc, phy_errcontrol;
  wire [7:0]  phy_rxdataesc_0, phy_rxdataesc_1, phy_rxdataesc_2, phy_rxdataesc_3;
  wire [3:0]  phy_rxtriggeresc_0, phy_rxtriggeresc_1, phy_rxtriggeresc_2, phy_rxtriggeresc_3;

  csi2rx_phy_harness u_phy (
    .clk_pad          (pad.clk_pad),
    .dat_pad          (pad.dat_pad),
    .cfg_clk          (crst.cfg_clk),
    .ref_clk          (crst.cfg_clk),
    .rstz             (phy_rstz),
    .shutdownz        (phyc.shutdownz),
    .enableclk        (phy_enableclk),
    .enable           (phy_enable),
    .forcerxmode      (phy_forcerxmode),
    .hsfreqrange      (phyc.hsfreqrange),
    .cfgclkfreqrange  (phyc.cfgclkfreqrange),
    .testclk          (phyc.testclk),
    .testclr          (phyc.testclr),
    .testen           (phyc.testen),
    .testdin          (phyc.testdin),
    .testdout         (phyc.testdout),
    .rxbyteclkhs      (phy_rxbyteclkhs),
    .rxclkactivehs    (phy_rxclkactivehs),
    .rxulpsclknot     (phy_rxulpsclknot),
    .stopstateclk     (phy_stopstateclk),
    .ulpsactivenotclk (phy_ulpsactivenotclk),
    .rxskewcalhs      (phy_rxskewcalhs),
    .rxdatahs_0       (phy_rxdatahs_0),
    .rxdatahs_1       (phy_rxdatahs_1),
    .rxdatahs_2       (phy_rxdatahs_2),
    .rxdatahs_3       (phy_rxdatahs_3),
    .rxvalidhs_0      (phy_rxvalidhs[0]),
    .rxvalidhs_1      (phy_rxvalidhs[1]),
    .rxvalidhs_2      (phy_rxvalidhs[2]),
    .rxvalidhs_3      (phy_rxvalidhs[3]),
    .rxactivehs_0     (phy_rxactivehs[0]),
    .rxactivehs_1     (phy_rxactivehs[1]),
    .rxactivehs_2     (phy_rxactivehs[2]),
    .rxactivehs_3     (phy_rxactivehs[3]),
    .rxsynchs_0       (phy_rxsynchs[0]),
    .rxsynchs_1       (phy_rxsynchs[1]),
    .rxsynchs_2       (phy_rxsynchs[2]),
    .rxsynchs_3       (phy_rxsynchs[3]),
    .errsoths_0       (phy_errsoths[0]),
    .errsoths_1       (phy_errsoths[1]),
    .errsoths_2       (phy_errsoths[2]),
    .errsoths_3       (phy_errsoths[3]),
    .errsotsynchs_0   (phy_errsotsynchs[0]),
    .errsotsynchs_1   (phy_errsotsynchs[1]),
    .errsotsynchs_2   (phy_errsotsynchs[2]),
    .errsotsynchs_3   (phy_errsotsynchs[3]),
    .stopstatedata_0  (phy_stopstatedata[0]),
    .stopstatedata_1  (phy_stopstatedata[1]),
    .stopstatedata_2  (phy_stopstatedata[2]),
    .stopstatedata_3  (phy_stopstatedata[3]),
    .ulpsactivenot_0  (phy_ulpsactivenot[0]),
    .ulpsactivenot_1  (phy_ulpsactivenot[1]),
    .ulpsactivenot_2  (phy_ulpsactivenot[2]),
    .ulpsactivenot_3  (phy_ulpsactivenot[3]),
    .rxclkesc_0       (phy_rxclkesc[0]),
    .rxclkesc_1       (phy_rxclkesc[1]),
    .rxclkesc_2       (phy_rxclkesc[2]),
    .rxclkesc_3       (phy_rxclkesc[3]),
    .rxdataesc_0      (phy_rxdataesc_0),
    .rxdataesc_1      (phy_rxdataesc_1),
    .rxdataesc_2      (phy_rxdataesc_2),
    .rxdataesc_3      (phy_rxdataesc_3),
    .rxvalidesc_0     (phy_rxvalidesc[0]),
    .rxvalidesc_1     (phy_rxvalidesc[1]),
    .rxvalidesc_2     (phy_rxvalidesc[2]),
    .rxvalidesc_3     (phy_rxvalidesc[3]),
    .rxlpdtesc_0      (phy_rxlpdtesc[0]),
    .rxlpdtesc_1      (phy_rxlpdtesc[1]),
    .rxlpdtesc_2      (phy_rxlpdtesc[2]),
    .rxlpdtesc_3      (phy_rxlpdtesc[3]),
    .rxulpsesc_0      (phy_rxulpsesc[0]),
    .rxulpsesc_1      (phy_rxulpsesc[1]),
    .rxulpsesc_2      (phy_rxulpsesc[2]),
    .rxulpsesc_3      (phy_rxulpsesc[3]),
    .rxtriggeresc_0   (phy_rxtriggeresc_0),
    .rxtriggeresc_1   (phy_rxtriggeresc_1),
    .rxtriggeresc_2   (phy_rxtriggeresc_2),
    .rxtriggeresc_3   (phy_rxtriggeresc_3),
    .erresc_0         (phy_erresc[0]),
    .erresc_1         (phy_erresc[1]),
    .erresc_2         (phy_erresc[2]),
    .erresc_3         (phy_erresc[3]),
    .errsyncesc_0     (phy_errsyncesc[0]),
    .errsyncesc_1     (phy_errsyncesc[1]),
    .errsyncesc_2     (phy_errsyncesc[2]),
    .errsyncesc_3     (phy_errsyncesc[3]),
    .errcontrol_0     (phy_errcontrol[0]),
    .errcontrol_1     (phy_errcontrol[1]),
    .errcontrol_2     (phy_errcontrol[2]),
    .errcontrol_3     (phy_errcontrol[3]),
    .state_main       (phyc.state_main)
  );

  ppi_glue u_glue (
    .ppi              (ppi),
    .rxbyteclkhs      (phy_rxbyteclkhs),
    .rxclkactivehs    (phy_rxclkactivehs),
    .rxulpsclknot     (phy_rxulpsclknot),
    .stopstateclk     (phy_stopstateclk),
    .ulpsactivenotclk (phy_ulpsactivenotclk),
    .rxskewcalhs      (phy_rxskewcalhs),
    .rxdatahs_0       (phy_rxdatahs_0),
    .rxdatahs_1       (phy_rxdatahs_1),
    .rxdatahs_2       (phy_rxdatahs_2),
    .rxdatahs_3       (phy_rxdatahs_3),
    .rxvalidhs        (phy_rxvalidhs),
    .rxactivehs       (phy_rxactivehs),
    .rxsynchs         (phy_rxsynchs),
    .errsoths         (phy_errsoths),
    .errsotsynchs     (phy_errsotsynchs),
    .stopstatedata    (phy_stopstatedata),
    .ulpsactivenot    (phy_ulpsactivenot),
    .rxclkesc         (phy_rxclkesc),
    .rxvalidesc       (phy_rxvalidesc),
    .rxlpdtesc        (phy_rxlpdtesc),
    .rxulpsesc        (phy_rxulpsesc),
    .erresc           (phy_erresc),
    .errsyncesc       (phy_errsyncesc),
    .errcontrol       (phy_errcontrol),
    .rxdataesc_0      (phy_rxdataesc_0),
    .rxdataesc_1      (phy_rxdataesc_1),
    .rxdataesc_2      (phy_rxdataesc_2),
    .rxdataesc_3      (phy_rxdataesc_3),
    .rxtriggeresc_0   (phy_rxtriggeresc_0),
    .rxtriggeresc_1   (phy_rxtriggeresc_1),
    .rxtriggeresc_2   (phy_rxtriggeresc_2),
    .rxtriggeresc_3   (phy_rxtriggeresc_3),
    .rstz             (phy_rstz),
    .enableclk        (phy_enableclk),
    .enable           (phy_enable),
    .forcerxmode      (phy_forcerxmode)
  );
`endif

  // ------------------------------------------------------------------------------------------
  // Test start
  // ------------------------------------------------------------------------------------------

  initial begin
    csi2rx_dut_cfg dut;
    dut = new("dut_cfg");
    dut.max_lanes           = PARA_MAX_LANES;
    dut.skew_depth           = PARA_SKEW_DEPTH;
    dut.fifo_af_margin       = PARA_FIFO_AF_MARGIN;
    dut.async_fifo_depth     = PARA_ASYNC_FIFO_DEPTH;
    dut.sp_fifo_depth        = PARA_SP_FIFO_DEPTH;
    dut.ecc_latency          = PARA_ECC_LATENCY;
    dut.line_buffer_depth    = PARA_LINE_BUFFER_DEPTH;
    dut.full_watermark       = PARA_FULL_WATERMARK;
    dut.stream_fifo_depth    = PARA_STREAM_FIFO_DEPTH;
    dut.dma_fifo_depth       = PARA_DMA_FIFO_DEPTH;
    dut.ts_incr              = PARA_TS_INCR;
    dut.n_extract            = PARA_N_EXTRACT;
    dut.meta_fifo_depth      = PARA_META_FIFO_DEPTH;
    dut.sync_stages          = PARA_SYNC_STAGES;
    dut.rst_tail             = PARA_RST_TAIL;
    dut.axis_fifo_depth      = PARA_AXIS_FIFO_DEPTH;
    dut.axi_data_width       = PARA_AXI_DATA_WIDTH;
    dut.axi_addr_width       = PARA_AXI_ADDR_WIDTH;
    dut.axi_id_width         = PARA_AXI_ID_WIDTH;
    dut.max_burst_beats      = PARA_MAX_BURST_BEATS;
    dut.max_outstanding      = PARA_MAX_OUTSTANDING;
    dut.raw_fifo_depth       = PARA_RAW_FIFO_DEPTH;
    dut.meta_data_fifo_depth = PARA_META_DATA_FIFO_DEPTH;
    dut.cmd_fifo_depth       = PARA_CMD_FIFO_DEPTH;
    dut.meta_max_burst_beats = PARA_META_MAX_BURST_BEATS;
    dut.async_mm_clk         = PARA_ASYNC_MM_CLK;
    dut.phy_rst_cycles       = PARA_PHY_RST_CYCLES;
    dut.irq_clr_timeout      = PARA_IRQ_CLR_TIMEOUT;
    uvm_config_db #(csi2rx_dut_cfg)::set(null, "uvm_test_top", "dut_cfg", dut);
`ifdef CSI2RX_PHY_MODE
    uvm_config_db #(bit)::set(null, "uvm_test_top", "phy_mode", 1'b1);
    uvm_config_db #(virtual phy_pad_if)::set(null, "uvm_test_top", "pad_vif", pad);
    uvm_config_db #(virtual phy_ctrl_if)::set(null, "uvm_test_top", "phy_ctrl_vif", phyc);
`else
    uvm_config_db #(bit)::set(null, "uvm_test_top", "phy_mode", 1'b0);
`endif
    uvm_config_db #(virtual clk_rst_if)::set(null, "uvm_test_top", "clk_rst_vif", crst);
    uvm_config_db #(virtual ppi_if)::set(null, "uvm_test_top", "ppi_vif", ppi);
    uvm_config_db #(virtual axil_if)::set(null, "uvm_test_top", "axil_vif", axil);
    uvm_config_db #(virtual axis_if)::set(null, "uvm_test_top", "axis_vif", axis);
    uvm_config_db #(axi4_vif_t)::set(null, "uvm_test_top", "axi4_vif", axi);
    uvm_config_db #(virtual irq_if)::set(null, "uvm_test_top", "irq_vif", irq);
    uvm_config_db #(virtual csi2rx_tap_if)::set(null, "uvm_test_top", "tap_vif", tap);
    run_test();
  end

  final print_result();

endmodule
