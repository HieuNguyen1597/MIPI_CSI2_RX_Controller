// File        : csi2rx_dut_cfg.svh
// Description : Parameter values of the DUT as elaborated, filled in by tb_top.

class csi2rx_dut_cfg extends uvm_object;

  `uvm_object_utils(csi2rx_dut_cfg)

  int unsigned max_lanes;
  int unsigned skew_depth;
  int unsigned fifo_af_margin;
  int unsigned async_fifo_depth;
  int unsigned sp_fifo_depth;
  int unsigned ecc_latency;
  int unsigned line_buffer_depth;
  int unsigned full_watermark;
  int unsigned stream_fifo_depth;
  int unsigned dma_fifo_depth;
  int unsigned ts_incr;
  int unsigned n_extract;
  int unsigned meta_fifo_depth;
  int unsigned sync_stages;
  int unsigned rst_tail;
  int unsigned axis_fifo_depth;
  int unsigned axi_data_width;
  int unsigned axi_addr_width;
  int unsigned axi_id_width;
  int unsigned max_burst_beats;
  int unsigned max_outstanding;
  int unsigned raw_fifo_depth;
  int unsigned meta_data_fifo_depth;
  int unsigned cmd_fifo_depth;
  int unsigned meta_max_burst_beats;
  int unsigned async_mm_clk;
  int unsigned phy_rst_cycles;
  int unsigned irq_clr_timeout;

  function new(string name = "csi2rx_dut_cfg");
    super.new(name);
  endfunction

  // Lanes physically built, one bit per lane.
  function bit [3:0] lanes_built();
    return 4'((1 << max_lanes) - 1);
  endfunction

  function string convert2string();
    return $sformatf({"MAX_LANES=%0d SKEW_DEPTH=%0d FIFO_AF_MARGIN=%0d ASYNC_FIFO_DEPTH=%0d ",
                      "SP_FIFO_DEPTH=%0d ECC_LATENCY=%0d LINE_BUFFER_DEPTH=%0d FULL_WATERMARK=%0d ",
                      "STREAM_FIFO_DEPTH=%0d DMA_FIFO_DEPTH=%0d TS_INCR=0x%08h N_EXTRACT=%0d ",
                      "META_FIFO_DEPTH=%0d SYNC_STAGES=%0d RST_TAIL=%0d AXIS_FIFO_DEPTH=%0d ",
                      "AXI_DATA_WIDTH=%0d ",
                      "AXI_ADDR_WIDTH=%0d AXI_ID_WIDTH=%0d MAX_BURST_BEATS=%0d ",
                      "MAX_OUTSTANDING=%0d ",
                      "RAW_FIFO_DEPTH=%0d META_DATA_FIFO_DEPTH=%0d CMD_FIFO_DEPTH=%0d ",
                      "META_MAX_BURST_BEATS=%0d ASYNC_MM_CLK=%0d PHY_RST_CYCLES=%0d ",
                      "IRQ_CLR_TIMEOUT=%0d"},
                     max_lanes, skew_depth, fifo_af_margin, async_fifo_depth, sp_fifo_depth,
                     ecc_latency, line_buffer_depth, full_watermark, stream_fifo_depth,
                     dma_fifo_depth, ts_incr, n_extract, meta_fifo_depth, sync_stages, rst_tail,
                     axis_fifo_depth, axi_data_width, axi_addr_width, axi_id_width, max_burst_beats,
                     max_outstanding, raw_fifo_depth, meta_data_fifo_depth, cmd_fifo_depth,
                     meta_max_burst_beats, async_mm_clk, phy_rst_cycles, irq_clr_timeout);
  endfunction

endclass
