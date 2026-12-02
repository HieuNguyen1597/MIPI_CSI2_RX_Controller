// File        : csi2rx_tap_if.sv
// Description : Signals between Interrupt & Error Aggregator (Block No. 11) and CSR & AXI4-Lite
//               Subordinate (Block No. 14) inside the core, with a few status values of Packet
//               Analyzer and Frame Context & Metadata Capture, the claims and status of the
//               DMA (Block No. 13), the drop causes of Line Buffer and Format Bridge, and the
//               frame events of Test Pattern Generator with the source selected by TPG Mux, all
//               in sys_clk. Assigned by tb_top and only read by the environment.
//               preset() loads a counter or the timestamp counter of the core with a value, for
//               the saturation and wrap cases; tb_top applies it with force and release between
//               two sys_clk edges.
`timescale 1ns/1fs

interface csi2rx_tap_if (input logic clk);

  // Block No. 11 outputs
  logic [23:0] irq_status;
  logic [31:0] error_capture;
  logic [31:0] ecc_err_cnt;
  logic [31:0] crc_err_cnt;
  logic [31:0] frame_drop_cnt;
  logic [15:0] lane_abort_cnt;
  logic [31:0] packet_cnt;
  logic        linebuf_ovf_sticky;
  logic        sp_fifo_ovf_sticky;
  logic        dma_ovf_sticky;
  // Block No. 14 to Block No. 11
  logic        global_irq_enable;
  logic [23:0] irq_enable_mask;
  logic [23:0] irq_clear_strobe;
  logic        soft_reset;
  logic        phy_rst_in_progress;
  // Reset of the sys_clk domain: resetn or full_reset, released by the reset synchroniser
  logic        sys_resetn;
  // Packet Analyzer and Frame Context & Metadata Capture
  logic [23:0] gsp_data;
  logic        gsp_pop;
  logic [31:0] frame_count;
  logic [63:0] timestamp;
  logic [13:0] frame_id_buf0;
  logic [13:0] frame_id_buf1;
  logic        meta_overflow;
  // DMA
  logic        dma_buf_claim;
  logic        dma_buf_index;
  logic        dma_drop;
  logic        dma_busy;
  logic        active_buffer;
  logic [1:0]  buf0_state;
  logic [1:0]  buf1_state;
  logic [15:0] buf0_last_valid_line;
  logic [15:0] buf1_last_valid_line;
  logic [7:0]  axi_fault_awid;
  logic [1:0]  axi_fault_resp;
  logic [31:0] axi_fault_awaddr;
  logic [15:0] bresp_slverr_count;
  logic [15:0] bresp_decerr_count;
  // Line Buffer and Format Bridge
  logic        linebuffer_full;
  logic [15:0] linebuf_fill;
  logic        fb_overflow;
  // Test Pattern Generator and TPG Mux
  logic        active_sel;
  logic        tpg_fs;
  logic        tpg_fe;
  logic [1:0]  tpg_fvc;

  // Preset requests, served by tb_top when preset_n differs from preset_done; id is a
  // csi2rx_preset_e of the environment package.
  int unsigned preset_id;
  logic [63:0] preset_val;
  int unsigned preset_n;
  int unsigned preset_done;

  task automatic preset(int unsigned id, logic [63:0] v);
    preset_id  = id;
    preset_val = v;
    preset_n++;
    wait (preset_done == preset_n);
  endtask

endinterface
