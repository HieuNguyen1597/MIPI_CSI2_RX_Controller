// File        : tpg_test.svh
// Description : Test Pattern Generator on the stream path, in PPI mode, with the sensor idle and
//               the DMA path disabled (MAS 6.7, 6.8, 9.1). stream_sb compares every pixel of
//               every line with the pattern of MAS 6.7, so each case checks the bars, the Bayer
//               order, the format, the width rounded down to a multiple of 4, the height and the
//               channels; irq_checker checks one frame_received per capture and no
//               line_buffer_full. Cases:
//               - RAW10 and RAW12, vertical and horizontal bars, the four CFA orders, one and two
//                 channels, widths that are not a multiple of 4 or 8, the minimum size 8 x 8;
//               - horizontal blanking of 40 and of 300 line cycles;
//               - blanking: with tpg_vblank of at least the frame height, so that Line Buffer is
//                 empty at the frame boundary, the frame period is (lines + tpg_vblank) x
//                 ((width >> 2) + tpg_hblank) + 2 sys_clk cycles, lines being 2 x tpg_height with
//                 two channels, when the stream drains a frame within that period (one pixel
//                 per beat at axis_aclk);
//               - a width below 8 does not start the generator, and correcting it starts it with
//                 no new write of tpg_enable;
//               - TPG_CONTROL, TPG_RESOLUTION and TPG_BLANKING written during a frame apply from
//                 the next frame;
//               - stalls of the ISP that fill Line Buffer stall the generator: no line_buffer_full,
//                 no drop.
//               CORE_STATUS.active_src reads 1 while the generator runs, and 0 once tpg_enable is
//               cleared and the frame in progress has ended; src_switch_pending then stays set
//               until the first sensor frame.

class tpg_test extends ctrl_base_test;

  `uvm_component_utils(tpg_test)

  localparam logic [23:0] F_BAD = 24'h00_5000;   // line_buffer_full, frame_dropped

  int unsigned t_w, t_h, t_hb, t_vb;
  bit          t_dual;

  function new(string name, uvm_component parent);
    super.new(name, parent);
  endfunction

  virtual task test_body();
    axis_pkg::axis_sink sink = env.axis.sink;
    wait (rst_checked);
    bring_up('0, 1'b1);
    wr(env.ral.irq_status, 32'h00FF_FFFF);

    run_case("RAW10 vertical RGGB", 64, 8, 1'b0, 1'b1, 2'b00, 1'b0, 0, 0, 3);
    run_case("RAW12 horizontal GRBG", 64, 16, 1'b1, 1'b0, 2'b01, 1'b0, 4, 16, 3);
    run_case("two channels RAW10 vertical GBRG", 32, 8, 1'b0, 1'b1, 2'b10, 1'b1, 2, 16, 3);
    stream_format(1'b1);
    run_case("two channels RAW12 horizontal BGGR, RAW16", 66, 9, 1'b1, 1'b0, 2'b11, 1'b1, 0, 16,
             2);
    stream_format(1'b0);
    run_case("minimum size", 11, 8, 1'b0, 1'b1, 2'b01, 1'b0, 0, 0, 2);
    run_case("width of 100 pixels", 100, 8, 1'b0, 1'b0, 2'b10, 1'b0, 1, 8, 2);
    run_case("hblank of 40", 32, 8, 1'b0, 1'b1, 2'b00, 1'b0, 40, 8, 2);
    run_case("hblank of 300", 16, 8, 1'b1, 1'b0, 2'b11, 1'b0, 300, 0, 2);

    `uvm_info("TPG", "width below 8, then corrected", UVM_LOW)
    begin
      int unsigned n;
      set_tpg(7, 8, 1'b0, 1'b1, 2'b00, 1'b0, 0, 0);
      n = env.ref_model.n_tpg;
      tpg_enable(1'b1);
      #(5000.0);
      if (env.ref_model.n_tpg != n) fail("Test Pattern Generator started with a width of 4");
      set_tpg(16, 8, 1'b0, 1'b1, 2'b00, 1'b0, 0, 0);
      wait_frames(2);
      tpg_stop();
    end

    `uvm_info("TPG", "settings written during a frame", UVM_LOW)
    set_tpg(64, 8, 1'b0, 1'b1, 2'b00, 1'b0, 0, 24);
    tpg_enable(1'b1);
    wait_frames(1);
    set_tpg(48, 12, 1'b1, 1'b0, 2'b11, 1'b1, 3, 30);
    wait_frames(2);
    set_tpg(40, 8, 1'b0, 1'b1, 2'b10, 1'b0, 0, 16);
    wait_frames(2);
    tpg_stop();

    `uvm_info("TPG", "ISP stalls", UVM_LOW)
    sink.ready_pct = 30;
    sink.set_mode(axis_pkg::AXIS_READY_RANDOM);
    run_case("RAW12 512 x 32 with TREADY 30 %", 512, 32, 1'b0, 1'b0, 2'b00, 1'b0, 0, 0, 2);
    sink.set_mode(axis_pkg::AXIS_READY_ON);

    flags('0, F_BAD, "after the Test Pattern Generator cases");
    expect_reg(env.ral.frame_drop_count, 32'd0, "after the Test Pattern Generator cases");
    frame(frame_h);
    expect_reg(env.ral.core_status, 32'h0, "after the first sensor frame", 32'h60);
    frame(frame_h);
  endtask

  // One case: settings, n frames, the frame period when tpg_vblank covers the frame, then stop.
  protected task run_case(string name, int unsigned w, int unsigned h, bit hor, bit raw10,
                          logic [1:0] cfa, bit dual, int unsigned hb, int unsigned vb,
                          int unsigned n);
    longint unsigned c0;
    `uvm_info("TPG", $sformatf("%s: %0d x %0d, hblank %0d, vblank %0d, %0d frames", name, w, h,
                               hb, vb, n), UVM_LOW)
    set_tpg(w, h, hor, raw10, cfa, dual, hb, vb);
    tpg_enable(1'b1);
    wait_frames(n - 1);
    c0 = env.ref_model.tpg_cycle;
    expect_reg(env.ral.core_status, 32'h20, {name, ", generator running"}, 32'h60);
    wait_frames(1);
    if (vb >= h && n > 1) begin
      int unsigned     lines = dual ? 2 * h : h;
      longint unsigned exp   = longint'(lines + vb) * longint'(((w & ~32'd3) >> 2) + hb) + 2;
      // One pixel per AXI4-Stream beat: when the stream cannot drain a frame within the period,
      // Line Buffer fills and stalls the generator, so the period is set by axis_aclk instead.
      real             drain = real'(lines) * real'(w & ~32'd3) * env.cfg.clk.sys_mhz
                               / env.cfg.clk.axis_mhz;
      if (drain > real'(exp))
        `uvm_info("TPG", $sformatf("%s: frame period not checked, %0.0f sys_clk cycles to drain",
                                   name, drain), UVM_LOW)
      else if (env.ref_model.tpg_cycle - c0 != exp)
        fail($sformatf("%s: frame period of %0d sys_clk cycles, expected %0d", name,
                       env.ref_model.tpg_cycle - c0, exp));
    end
    tpg_stop();
  endtask

  protected task set_tpg(int unsigned w, int unsigned h, bit hor, bit raw10, logic [1:0] cfa,
                         bit dual, int unsigned hb, int unsigned vb);
    t_w = w;
    t_h = h;
    t_hb = hb;
    t_vb = vb;
    t_dual = dual;
    env.ral.tpg_resolution.tpg_width.set(w);
    env.ral.tpg_resolution.tpg_height.set(h);
    wr(env.ral.tpg_resolution, env.ral.tpg_resolution.get());
    env.ral.tpg_blanking.tpg_hblank.set(hb);
    env.ral.tpg_blanking.tpg_vblank.set(vb);
    wr(env.ral.tpg_blanking, env.ral.tpg_blanking.get());
    env.ral.tpg_control.tpg_pattern.set(hor);
    env.ral.tpg_control.tpg_pixel_format.set(raw10);
    env.ral.tpg_control.tpg_cfa_order.set(cfa);
    env.ral.tpg_control.tpg_dual_vc_en.set(dual);
    wr(env.ral.tpg_control, env.ral.tpg_control.get());
  endtask

  protected task tpg_enable(bit on);
    env.ral.tpg_control.tpg_enable.set(on);
    wr(env.ral.tpg_control, env.ral.tpg_control.get());
  endtask

  // Waits for the end of a frame of the generator on VC0.
  protected task wait_tpg_fe();
    @(posedge tap_vif.clk iff (tap_vif.active_sel === 1'b1 && tap_vif.tpg_fvc === 2'd0 &&
                               tap_vif.tpg_fe === 1'b1));
  endtask

  // Waits for n more frames of the generator on VC0.
  protected task wait_frames(int unsigned n);
    repeat (n) begin
      longint unsigned c = env.ref_model.tpg_cycle;
      fork
        begin
          fork
            wait (env.ref_model.tpg_cycle != c);
            #(400_000.0);
          join_any
          disable fork;
        end
      join
      if (env.ref_model.tpg_cycle == c) begin
        fail("no frame of the Test Pattern Generator");
        return;
      end
    end
  endtask

  // Clears tpg_enable and waits for CORE_STATUS.active_src to read 0. src_switch_pending stays
  // set until the first Start of Frame of the sensor (MAS 6.8).
  protected task tpg_stop();
    uvm_reg_data_t v;
    tpg_enable(1'b0);
    for (int k = 0; k < 400; k++) begin
      #(1000.0);
      rd(env.ral.core_status, v);
      if (v[5] == 1'b0) break;
    end
    if (v[6:5] != 2'b10)
      fail($sformatf("CORE_STATUS 0x%08h after tpg_enable cleared", v));
  endtask

  // STREAM_CONFIG.stream_format, changed while the stream path is disabled.
  protected task stream_format(bit raw16);
    env.ral.stream_config.axis_enable.set(1'b0);
    wr(env.ral.stream_config, env.ral.stream_config.get());
    env.ral.stream_config.stream_format.set(raw16);
    wr(env.ral.stream_config, env.ral.stream_config.get());
    #(3000.0);
    env.ral.stream_config.axis_enable.set(1'b1);
    wr(env.ral.stream_config, env.ral.stream_config.get());
  endtask

endclass
