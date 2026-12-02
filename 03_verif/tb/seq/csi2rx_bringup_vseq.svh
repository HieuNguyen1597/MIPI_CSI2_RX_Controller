// File        : csi2rx_bringup_vseq.svh
// Description : Bring-up of MAS 9.1 on the image sensor, steps 1 to 14. Runs the steps from
//               first_step to last_step, so that a test can check between them; the object keeps
//               its settings when started again. The software checks of the sequence are made
//               here: IP_VERSION, the end of the PHY reset, Stop State of the active lanes within
//               stop_timeout_ns, cl_rxclkactivehs within clk_timeout_ns, and active_lanes_applied.
//               Step 9 runs when dma_on is 1. Step 14 waits up to capture_timeout_ns for
//               IRQ_STATUS.frame_received and then reads FRAME_COUNT; the sensor must be sending
//               frames meanwhile, so it runs only when last_step is set to 14.

class csi2rx_bringup_vseq extends csi2rx_base_vseq;

  `uvm_object_utils(csi2rx_bringup_vseq)

  int unsigned first_step = 1;
  int unsigned last_step  = 13;

  // Step 4
  int unsigned lanes           = 1;
  bit          vc_exposure_map = 1'b0;
  // Step 7
  logic [5:0]  metadata_dt         = 6'h12;
  bit          metadata_capture_en = 1'b0;
  bit          fnum_check_en       = 1'b0;
  logic [15:0] expected_width      = '0;
  logic [15:0] expected_height     = '0;
  logic [31:0] metadata_record_id  = '0;
  // Step 8
  bit          stream_format          = 1'b0;
  bit          stream_follow_dma_drop = 1'b0;
  // Step 9
  bit          dma_on           = 1'b1;
  logic [31:0] buf0_addr        = 32'h1000_0000;
  logic [31:0] buf1_addr        = 32'h1010_0000;
  logic [31:0] buf_size         = 32'h0001_0000;
  logic [31:0] meta_area_size   = 32'h0000_0100;
  logic [15:0] bytes_per_line   = 16'd320;
  logic [7:0]  line_padding     = '0;
  bit          dma_format       = 1'b0;
  bit          err_frame_policy = 1'b1;
  // Step 11
  logic [23:0] irq_mask = '1;

  realtime     reset_timeout_ns   = 100_000.0;
  realtime     stop_timeout_ns    = 1_000_000.0;
  realtime     clk_timeout_ns     = 50_000.0;
  realtime     capture_timeout_ns = 200_000.0;

  // Results
  realtime     t_stop_state;     // end of step 6
  realtime     t_clk_active;     // end of step 13
  realtime     t_capture;        // frame_received seen at step 14
  logic [31:0] frame_count;      // FRAME_COUNT read at step 14

  function new(string name = "csi2rx_bringup_vseq");
    super.new(name);
  endfunction

  function logic [3:0] lane_mask();
    return 4'((1 << lanes) - 1);
  endfunction

  task body();
    for (int unsigned s = first_step; s <= last_step; s++) begin
      case (s)
        1:  step_ip_version();
        2:  step_phy_reset();
        3:  step_reset_done();
        4:  step_lanes();
        5:  step_phy_enable();
        6:  step_stop_state();
        7:  step_receive_path();
        8:  step_stream_path();
        9:  if (dma_on) step_dma_path();
        10: step_core_enable();
        11: step_irq();
        12: step_sensor_start();
        13: step_clock_active();
        14: step_first_capture();
        default: `uvm_fatal("BRINGUP", $sformatf("no step %0d", s))
      endcase
    end
  endtask

  // ------------------------------------------------------------------------------------------
  // Steps
  // ------------------------------------------------------------------------------------------

  local task step_ip_version();
    uvm_reg_data_t v;
    rd(ral.ip_version, v);
    if (v != 32'h0001_0200) `uvm_error("BRINGUP", $sformatf("IP_VERSION 0x%08h", v))
    else `uvm_info("BRINGUP", "step 1: IP_VERSION 0x00010200", UVM_LOW)
  endtask

  local task step_phy_reset();
    wr(ral.phy_config, ral.phy_config.get_mirrored_value() |
                       (uvm_reg_data_t'(1) << ral.phy_config.dphy_rst_req.get_lsb_pos()));
    `uvm_info("BRINGUP", "step 2: dphy_rst_req", UVM_LOW)
  endtask

  local task step_reset_done();
    uvm_reg_data_t v;
    bit            ok;
    poll(ral.core_status.reset_in_progress, 0, reset_timeout_ns, 100.0, v, ok);
    if (!ok) `uvm_error("BRINGUP", "reset_in_progress still 1")
    else `uvm_info("BRINGUP", "step 3: reset_in_progress 0", UVM_LOW)
  endtask

  local task step_lanes();
    ral.protocol_config.active_lanes.set(lane_code(lanes));
    ral.protocol_config.vc_exposure_map.set(vc_exposure_map);
    update_reg(ral.protocol_config);
    `uvm_info("BRINGUP", $sformatf("step 4: active_lanes %0d", lane_code(lanes)), UVM_LOW)
  endtask

  local task step_phy_enable();
    ral.phy_config.phy_enable.set(1);
    ral.phy_config.cl_enable.set(1);
    ral.phy_config.dl_enable.set(lane_mask());
    update_reg(ral.phy_config);
    `uvm_info("BRINGUP", $sformatf("step 5: lanes %b enabled", lane_mask()), UVM_LOW)
  endtask

  // Stop State on the clock lane and on every active data lane.
  local task step_stop_state();
    uvm_reg_data_t ps, ls;
    realtime       t0 = $realtime;
    bit            ok;
    forever begin
      rd(ral.phy_status, ps);
      rd(ral.lane_status, ls);
      ok = (fld(ral.phy_status.cl_stopstate, ps) == 1) && (stop_bits(ls) == lane_mask());
      if (ok || $realtime - t0 >= stop_timeout_ns) break;
      #(1000.0);
    end
    t_stop_state = $realtime;
    if (!ok)
      `uvm_error("BRINGUP", $sformatf({"no Stop State after %0.1f us: PHY_STATUS 0x%08h ",
                                       "LANE_STATUS 0x%08h"}, stop_timeout_ns / 1000.0, ps, ls))
    else
      `uvm_info("BRINGUP", "step 6: Stop State on the clock lane and the active lanes", UVM_LOW)
  endtask

  local task step_receive_path();
    ral.metadata_dt_config.metadata_dt.set(metadata_dt);
    ral.metadata_dt_config.metadata_capture_en.set(metadata_capture_en);
    ral.metadata_dt_config.fnum_check_en.set(fnum_check_en);
    update_reg(ral.metadata_dt_config);
    ral.expected_resolution.expected_width.set(expected_width);
    ral.expected_resolution.expected_height.set(expected_height);
    update_reg(ral.expected_resolution);
    wr(ral.metadata_record_id, metadata_record_id);
    `uvm_info("BRINGUP", "step 7: receive path", UVM_LOW)
  endtask

  // stream_format is changed only with axis_enable at 0.
  local task step_stream_path();
    uvm_reg_data_t axis_en = ral.stream_config.axis_enable.get_mirrored_value();
    ral.stream_config.stream_follow_dma_drop.set(stream_follow_dma_drop);
    if (ral.stream_config.stream_format.get_mirrored_value() != stream_format) begin
      ral.stream_config.axis_enable.set(0);
      update_reg(ral.stream_config);
      ral.stream_config.stream_format.set(stream_format);
      update_reg(ral.stream_config);
      ral.stream_config.axis_enable.set(axis_en);
    end
    update_reg(ral.stream_config);
    `uvm_info("BRINGUP", "step 8: stream path", UVM_LOW)
  endtask

  local task step_dma_path();
    wr(ral.dma_buffer0_addr, buf0_addr);
    wr(ral.dma_buffer1_addr, buf1_addr);
    wr(ral.dma_buffer_size, buf_size);
    wr(ral.meta_area_size, meta_area_size);
    ral.line_pitch.bytes_per_line.set(bytes_per_line);
    ral.line_pitch.line_padding.set(line_padding);
    update_reg(ral.line_pitch);
    update_reg(ral.dma_attr);
    ral.dma_control.dma_enable.set(0);
    ral.dma_control.dma_start.set(0);
    ral.dma_control.dma_format.set(dma_format);
    ral.dma_control.err_frame_policy.set(err_frame_policy);
    update_reg(ral.dma_control);
    ral.dma_control.dma_enable.set(1);
    ral.dma_control.dma_start.set(1);
    update_reg(ral.dma_control);
    `uvm_info("BRINGUP", "step 9: DMA path enabled and started", UVM_LOW)
  endtask

  local task step_core_enable();
    ral.core_config.core_enable.set(1);
    update_reg(ral.core_config);
    `uvm_info("BRINGUP", "step 10: core_enable", UVM_LOW)
  endtask

  local task step_irq();
    wr(ral.irq_status, 32'h00FF_FFFF);
    ral.irq_enable.irq_enable_mask.set(irq_mask);
    update_reg(ral.irq_enable);
    ral.global_irq_enable.global_enable.set(1);
    update_reg(ral.global_irq_enable);
    `uvm_info("BRINGUP", "step 11: interrupt flags cleared, interrupts enabled", UVM_LOW)
  endtask

  local task step_sensor_start();
    csi2_tx_clock_seq seq;
    if (env.csi2_tx == null) `uvm_fatal("BRINGUP", "step 12 needs the csi2_tx agent")
    seq    = csi2_tx_clock_seq::type_id::create("clock_seq");
    seq.hs = 1'b1;
    seq.start(env.csi2_tx.sqr, this);
    `uvm_info("BRINGUP", "step 12: clock lane in High-Speed mode", UVM_LOW)
  endtask

  // active_lanes_applied is read once, as the MAS sequence does. On a mismatch the read is
  // repeated for a while to show whether the value arrives later.
  local task step_clock_active();
    uvm_reg_data_t v;
    bit            ok;
    poll(ral.phy_status.cl_rxclkactivehs, 1, clk_timeout_ns, 100.0, v, ok);
    t_clk_active = $realtime;
    if (!ok) begin
      `uvm_error("BRINGUP", $sformatf("cl_rxclkactivehs still 0 after %0.1f us",
                                      clk_timeout_ns / 1000.0))
      return;
    end
    rd(ral.protocol_config, v);
    if (fld(ral.protocol_config.active_lanes_applied, v) != lane_code(lanes)) begin
      realtime t0 = $realtime;
      `uvm_error("BRINGUP", $sformatf("active_lanes_applied %0d, active_lanes %0d",
                                      fld(ral.protocol_config.active_lanes_applied, v),
                                      lane_code(lanes)))
      poll(ral.protocol_config.active_lanes_applied, lane_code(lanes), 10_000.0, 100.0, v, ok);
      `uvm_info("BRINGUP", $sformatf("active_lanes_applied %s %0.1f ns later",
                                     ok ? "matched" : "still different", $realtime - t0),
                UVM_LOW)
    end
    else
      `uvm_info("BRINGUP", $sformatf("step 13: cl_rxclkactivehs 1, active_lanes_applied %0d",
                                     lane_code(lanes)), UVM_LOW)
  endtask

  local task step_first_capture();
    uvm_reg_data_t v;
    bit            ok;
    poll(ral.irq_status.frame_received, 1, capture_timeout_ns, 200.0, v, ok);
    t_capture = $realtime;
    if (!ok) begin
      `uvm_error("BRINGUP", $sformatf("no frame_received after %0.1f us: IRQ_STATUS 0x%08h",
                                      capture_timeout_ns / 1000.0, v))
      return;
    end
    rd(ral.frame_count, v);
    frame_count = v[31:0];
    if (frame_count == 0) `uvm_error("BRINGUP", "frame_received set, FRAME_COUNT 0")
    else `uvm_info("BRINGUP", $sformatf("step 14: frame_received, FRAME_COUNT %0d", frame_count),
                   UVM_LOW)
  endtask

  // laneX_stopstate of LANE_STATUS, one bit per lane.
  function logic [3:0] stop_bits(uvm_reg_data_t v);
    for (int x = 0; x < 4; x++) stop_bits[x] = v[8 * x];
  endfunction

endclass
