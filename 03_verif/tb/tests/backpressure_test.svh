// File        : backpressure_test.svh
// Description : TREADY patterns of the ISP, in PPI mode on +LANES lanes, RAW10 frames of
//               512 x 20 on VC0 with the DMA path disabled. Two frames with each pattern:
//               TREADY random at 50 % and 90 %, in bursts high and low for 1 to 16 cycles each,
//               and inverted on every cycle; then TREADY held low for 5 us during a frame,
//               which Line Buffer absorbs below FULL_WATERMARK. Line Buffer must not fill during
//               these parts, unless axis_aclk runs below 300 MHz (+AXIS_MHZ), where the stream
//               cannot follow the link and drops are expected throughout.
//               Last, TREADY held low from the start of a frame until 2 us after Line Buffer
//               reaches FULL_WATERMARK (20 lines of 128 entries do not fit below it): Control FSM
//               drops the capture with IRQ_STATUS.line_buffer_full and its abort beats, which
//               leave once TREADY is high again; the next frame may be lost while the abort is in
//               progress, and the frames after it are received whole.
//               BUFFER_STATUS.linebuf_overflow must stay 0: Control FSM stops the payload within
//               the reaction budget of Line Buffer.
//               Then soft_reset with TREADY held low and two lines in the stream FIFO, the ISP
//               reset with the IP: the lines are discarded, and the frames after it are received
//               whole.
//               stream_sb compares the stream, axis_monitor checks that a beat waiting for TREADY
//               does not change.

class backpressure_test extends ctrl_base_test;

  `uvm_component_utils(backpressure_test)

  localparam logic [23:0] F_LBFULL = 24'h00_1000;

  function new(string name, uvm_component parent);
    super.new(name, parent);
    frame_w = 512;
    frame_h = 20;
  endfunction

  virtual task test_body();
    bit                 slow = (cfg.clk.axis_mhz < 300.0);
    axis_pkg::axis_sink sink = env.axis.sink;
    uvm_reg_data_t      v;
    wait (rst_checked);
    env.stream_sb.abort_window_ns = 400_000.0;
    env.ctrl_model.lbfull_ok      = slow;
    bring_up('0, 1'b1);

    `uvm_info("BACKPRESSURE", "TREADY random 50 %", UVM_LOW)
    sink.ready_pct = 50;
    sink.set_mode(axis_pkg::AXIS_READY_RANDOM);
    repeat (2) frame(frame_h);
    `uvm_info("BACKPRESSURE", "TREADY random 90 %", UVM_LOW)
    sink.ready_pct = 90;
    repeat (2) frame(frame_h);
    `uvm_info("BACKPRESSURE", "TREADY in bursts", UVM_LOW)
    sink.high_max = 16;
    sink.low_max  = 16;
    sink.set_mode(axis_pkg::AXIS_READY_BURST);
    repeat (2) frame(frame_h);
    `uvm_info("BACKPRESSURE", "TREADY inverted on every cycle", UVM_LOW)
    sink.set_mode(axis_pkg::AXIS_READY_TOGGLE);
    repeat (2) frame(frame_h);
    sink.set_mode(axis_pkg::AXIS_READY_ON);
    `uvm_info("BACKPRESSURE", "TREADY low for 5 us", UVM_LOW)
    fork
      frame(frame_h);
      begin
        #(5000.0);
        sink.hold_low(5000.0);
      end
    join
    frame(frame_h);
    env.stream_sb.wait_drained();
    if (!slow) begin
      rd(env.ral.irq_status, v);
      if (v[23:0] & F_LBFULL) fail("line_buffer_full set with TREADY stalls below the watermark");
    end

    `uvm_info("BACKPRESSURE", "TREADY low until Line Buffer is full", UVM_LOW)
    env.ctrl_model.lbfull_ok = 1'b1;
    wr(env.ral.irq_status, 32'h00FF_FFFF);
    fork
      frame(frame_h);
      begin
        sink.hold(1'b1);
        fork
          wait (tap_vif.linebuffer_full === 1'b1);
          #(400_000.0);
        join_any
        disable fork;
        #(2000.0);
        sink.hold(1'b0);
      end
    join
    repeat (3) frame(frame_h);
    rd(env.ral.irq_status, v);
    if (!(v[23:0] & F_LBFULL)) fail("line_buffer_full not set after TREADY held low");
    rd(env.ral.buffer_status, v);
    if (v[env.ral.buffer_status.linebuf_overflow.get_lsb_pos()] !== 1'b0)
      fail($sformatf("BUFFER_STATUS 0x%08h: linebuf_overflow set", v));

    // The ISP is reset by the same software sequence (MAS 6.14): the beat waiting at the output
    // and the lines in the stream FIFO are discarded.
    `uvm_info("BACKPRESSURE", "soft_reset with TREADY held low", UVM_LOW)
    env.stream_sb.wait_drained();
    sink.hold(1'b1);
    frame(2);
    #(3000.0);
    env.axis.mon.isp_reset = 1'b1;
    soft_reset(1'b1);
    env.stream_sb.discard_expected();
    #(500.0);
    soft_reset(1'b0);
    #(2000.0);
    env.axis.mon.isp_reset = 1'b0;
    sink.hold(1'b0);
    repeat (2) frame(frame_h);
  endtask

endclass
