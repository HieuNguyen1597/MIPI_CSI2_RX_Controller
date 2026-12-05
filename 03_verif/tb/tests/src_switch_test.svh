// File        : src_switch_test.svh
// Description : Source switch of TPG Mux between the sensor and the Test Pattern Generator, in
//               PPI mode, with the stream path enabled and the DMA path disabled (MAS 6.8, 9.1).
//               - Sensor idle: tpg_enable selects the generator within 2 us, and clearing it
//                 returns to the sensor once the frame in progress has ended, src_switch_pending
//                 staying set until the first sensor frame; the sensor frames that follow are
//                 received whole.
//               - Sensor frame in flight: tpg_enable set after its Frame Start leaves
//                 CORE_STATUS with src_switch_pending set and active_src clear until its Frame
//                 End; the frame is received whole, and the generator frames follow.
//               - Generator frame in flight: tpg_enable cleared after its Frame Start leaves
//                 src_switch_pending and active_src set until the frame has ended; set again
//                 before that, it keeps the generator running.
//               - tpg_enable cleared in the vertical blanking of the generator, with no frame in
//                 flight: TPG Mux returns to the sensor, and the next sensor frames are received
//                 whole.
//               - tpg_enable set during a sensor frame and cleared again before its Frame End:
//                 the sensor stays selected, the frame and the next ones are received whole.
//               - soft_reset with the generator selected, during its vertical blanking: TPG Mux
//                 returns to the sensor, then selects the generator again, whose next frames are
//                 received whole.
//               stream_sb checks that no line is mixed or truncated; irq_checker checks the end of
//               each capture, the last sensor capture ending at the switch.

class src_switch_test extends tpg_test;

  `uvm_component_utils(src_switch_test)

  function new(string name, uvm_component parent);
    super.new(name, parent);
  endfunction

  virtual task test_body();
    wait (rst_checked);
    bring_up('0, 1'b1);
    wr(env.ral.irq_status, 32'h00FF_FFFF);
    repeat (2) frame(frame_h);

    `uvm_info("SWITCH", "sensor idle", UVM_LOW)
    set_tpg(64, 8, 1'b0, 1'b1, 2'b00, 1'b0, 0, 8);
    tpg_enable(1'b1);
    #(2000.0);
    expect_reg(env.ral.core_status, 32'h20, "2 us after tpg_enable set", 32'h60);
    wait_frames(2);
    tpg_stop();
    repeat (2) frame(frame_h);
    expect_reg(env.ral.core_status, 32'h0, "after the sensor frames", 32'h60);

    `uvm_info("SWITCH", "sensor frame in flight", UVM_LOW)
    fnum++;
    send(csi2_short_pkt(2'd0, CSI2_DT_FS, fnum));
    send(line_pkt(2'd0));
    tpg_enable(1'b1);
    #(1000.0);
    expect_reg(env.ral.core_status, 32'h40, "sensor frame open, tpg_enable set", 32'h60);
    repeat (frame_h - 1) send(line_pkt(2'd0));
    expect_reg(env.ral.core_status, 32'h40, "before the sensor Frame End", 32'h60);
    send(csi2_short_pkt(2'd0, CSI2_DT_FE, fnum));
    wait_frames(2);
    expect_reg(env.ral.core_status, 32'h20, "after the sensor Frame End", 32'h60);

    `uvm_info("SWITCH", "generator frame in flight", UVM_LOW)
    tpg_stop();
    set_tpg(256, 32, 1'b1, 1'b0, 2'b01, 1'b0, 0, 0);
    tpg_enable(1'b1);
    wait_frames(1);
    tpg_enable(1'b0);
    #(500.0);
    expect_reg(env.ral.core_status, 32'h60, "generator frame open, tpg_enable cleared", 32'h60);
    tpg_enable(1'b1);
    wait_frames(1);
    expect_reg(env.ral.core_status, 32'h20, "tpg_enable set again during the frame", 32'h60);
    tpg_stop();
    repeat (2) frame(frame_h);
    expect_reg(env.ral.core_status, 32'h0, "after the sensor frames", 32'h60);

    `uvm_info("SWITCH", "tpg_enable cleared in the generator blanking", UVM_LOW)
    set_tpg(16, 8, 1'b0, 1'b1, 2'b00, 1'b0, 0, 4000);
    tpg_enable(1'b1);
    wait_tpg_fe();
    #(500.0);
    tpg_stop();
    repeat (2) frame(frame_h);
    expect_reg(env.ral.core_status, 32'h0, "after the sensor frames", 32'h60);

    `uvm_info("SWITCH", "switch to the generator withdrawn during a sensor frame", UVM_LOW)
    fnum++;
    send(csi2_short_pkt(2'd0, CSI2_DT_FS, fnum));
    send(line_pkt(2'd0));
    tpg_enable(1'b1);
    #(1000.0);
    tpg_enable(1'b0);
    repeat (frame_h - 1) send(line_pkt(2'd0));
    send(csi2_short_pkt(2'd0, CSI2_DT_FE, fnum));
    repeat (2) frame(frame_h);
    expect_reg(env.ral.core_status, 32'h0, "after the sensor frames", 32'h60);

    `uvm_info("SWITCH", "soft_reset with the generator selected", UVM_LOW)
    set_tpg(64, 8, 1'b0, 1'b0, 2'b10, 1'b1, 0, 64);
    tpg_enable(1'b1);
    wait_frames(1);
    // Two channels of 8 lines of 16 cycles, then 64 blank lines.
    #(2000.0);
    soft_reset_pulse();
    wait_frames(2);
    expect_reg(env.ral.core_status, 32'h20, "after soft_reset", 32'h60);
    tpg_stop();
    repeat (2) frame(frame_h);
    expect_reg(env.ral.core_status, 32'h0, "after the sensor frames", 32'h60);
    flags('0, F_BAD, "after the switches");
  endtask

endclass
