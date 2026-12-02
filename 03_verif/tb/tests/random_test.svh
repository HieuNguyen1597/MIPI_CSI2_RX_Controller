// File        : random_test.svh
// Description : Random traffic on the sensor path, in PPI mode on +LANES lanes, with the stream
//               path and the DMA path enabled. Drawn from the seed:
//               - frame size (64 to 128 pixels by 4 to 10 lines of RAW10), RAW16 or native packing
//                 on each path, the line padding of the DMA;
//               - the waits of the AXI4 slave (AWREADY, WREADY, BVALID);
//               - for each of 12 steps: a frame, a staggered HDR capture, a frame with a CRC error
//                 on one line, a frame with errsoths on one line, generic short packets between
//                 frames, a change of the TREADY pattern of the ISP, or a stall of the AXI4
//                 slave.
//               Every checker runs: stream_sb and mem_sb for the pixels, irq_checker and reg_sb
//               for the events and the registers read, axi_checker for the DMA bursts.

class random_test extends dma_base_test;

  `uvm_component_utils(random_test)

  localparam int unsigned STEPS = 12;

  bit stream_raw16;

  function new(string name, uvm_component parent);
    super.new(name, parent);
    frame_w = 4 * $urandom_range(32, 16);
    frame_h = $urandom_range(10, 4);
    raw16   = $urandom_range(1, 0);
    pad     = 8 * $urandom_range(2, 0);
    stream_raw16 = $urandom_range(1, 0);
  endfunction

  protected virtual function void setup_vseq(csi2rx_bringup_vseq v);
    super.setup_vseq(v);
    v.stream_format = stream_raw16;
  endfunction

  function void build_phase(uvm_phase phase);
    super.build_phase(phase);
    cfg.mem.aw_wait_max = $urandom_range(8, 0);
    cfg.mem.w_wait_max  = $urandom_range(4, 0);
    cfg.mem.b_wait_max  = cfg.mem.b_wait_min + $urandom_range(40, 0);
  endfunction

  virtual task test_body();
    axis_pkg::axis_sink sink = env.axis.sink;
    csi2_pkt            q [$];
    wait (rst_checked);
    env.stream_sb.abort_window_ns = 400_000.0;
    env.ctrl_model.lbfull_ok      = 1'b1;
    `uvm_info("RANDOM", $sformatf({"%0d x %0d, stream %s, DMA %s, padding %0d, AXI waits AW ",
                                   "0-%0d W 0-%0d B %0d-%0d"}, frame_w, frame_h,
                                  stream_raw16 ? "RAW16" : "native", raw16 ? "RAW16" : "native",
                                  pad, cfg.mem.aw_wait_max, cfg.mem.w_wait_max,
                                  cfg.mem.b_wait_min, cfg.mem.b_wait_max), UVM_LOW)
    bring_up_dma();
    for (int unsigned s = 0; s < STEPS; s++) begin
      int unsigned k = $urandom_range(99);
      if (k < 35) begin
        `uvm_info("RANDOM", $sformatf("step %0d: frame", s), UVM_LOW)
        frame(frame_h);
      end
      else if (k < 50) begin
        `uvm_info("RANDOM", $sformatf("step %0d: staggered HDR capture", s), UVM_LOW)
        hdr_pkts(q, 1'b0, frame_h, $urandom_range(2, 1));
        send_all(q);
      end
      else if (k < 60) begin
        int crc_line = $urandom_range(frame_h - 1, 0);
        `uvm_info("RANDOM", $sformatf("step %0d: CRC error on line %0d", s, crc_line), UVM_LOW)
        frame(frame_h, crc_line);
      end
      else if (k < 70) begin
        int unsigned y = $urandom_range(frame_h - 1, 0);
        `uvm_info("RANDOM", $sformatf("step %0d: errsoths on line %0d", s, y), UVM_LOW)
        sot_frame(y);
      end
      else if (k < 80) begin
        int unsigned n = $urandom_range(3, 1);
        `uvm_info("RANDOM", $sformatf("step %0d: %0d generic short packets", s, n), UVM_LOW)
        repeat (n) send(csi2_short_pkt(2'd0, 6'(8 + $urandom_range(7)), 16'($urandom())));
        #(3000.0);
        drain_gsp();
      end
      else if (k < 90) begin
        int unsigned m = $urandom_range(2);
        `uvm_info("RANDOM", $sformatf("step %0d: TREADY pattern %0d", s, m), UVM_LOW)
        sink.ready_pct = $urandom_range(100, 50);
        sink.high_max  = $urandom_range(16, 1);
        sink.low_max   = $urandom_range(8, 1);
        case (m)
          0:       sink.set_mode(axis_pkg::AXIS_READY_RANDOM);
          1:       sink.set_mode(axis_pkg::AXIS_READY_BURST);
          default: sink.set_mode(axis_pkg::AXIS_READY_ON);
        endcase
        frame(frame_h);
      end
      else begin
        realtime t = 100.0 * $urandom_range(30, 5);
        `uvm_info("RANDOM", $sformatf("step %0d: AXI4 slave stalled for %0.1f ns", s, t),
                  UVM_LOW)
        cfg.mem.stall(t);
        frame(frame_h);
      end
    end
    sink.set_mode(axis_pkg::AXIS_READY_ON);
    finish();
  endtask

  // A frame whose line y is sent with errsoths on lane 0.
  local task sot_frame(int unsigned y);
    fnum++;
    send(csi2_short_pkt(2'd0, CSI2_DT_FS, fnum));
    for (int unsigned i = 0; i < frame_h; i++)
      send(line_pkt(2'd0), (i == y) ? 4'b0001 : 4'b0000);
    send(csi2_short_pkt(2'd0, CSI2_DT_FE, fnum));
  endtask

endclass
