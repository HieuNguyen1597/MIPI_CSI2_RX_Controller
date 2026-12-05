// File        : irq_test.svh
// Description : Interrupt flags, csi2_irq, the event counters and ERROR_CAPTURE, in PPI mode on
//               +LANES lanes, with the stream and DMA paths disabled. Bring-up of MAS 9.1 with
//               every IRQ_ENABLE bit at 0 and the frame number check on, then each case below
//               sends its packets, and the routine of MAS 9.2 (csi2rx_isr_vseq) reads IRQ_STATUS,
//               clears it and reads the registers of each flag. Every case must set the flags it
//               names; irq_checker checks every flag, counter step, ERROR_CAPTURE value and
//               csi2_irq cycle against the control model, and reg_sb every status register read.
//               - with IRQ_ENABLE 0: flags set, csi2_irq low, routine polled;
//               - with IRQ_ENABLE all 1: the routine runs on csi2_irq;
//               - with GLOBAL_IRQ_ENABLE 0: csi2_irq stays low;
//               - clear held in ST_BWAIT: IRQ_STATUS.sot_error written with 1 while errsoths is
//                 held on lane 0 for a whole burst;
//               - counters preset near their maximum: the saturating counters stop at it and
//                 PACKET_COUNT wraps to 0;
//               - soft_reset during a burst, and a burst with a SoT error while soft_reset is 1:
//                 not recorded; frames are received again after the reset.
//               Cases: frames, header with one bit error, header with two, CRC error, burst cut
//               in a packet, unsupported Data Type, Frame End with no frame open on both
//               channels, a frame with a CRC error, a staggered HDR capture with a CRC error in
//               the VC1 frame, SoT error, SoT sync error, frame number jump, frame one line
//               short, line ending inside a pixel unit, short packet FIFO overflow, clock lane
//               Stop State.

class irq_test extends ctrl_base_test;

  `uvm_component_utils(irq_test)

  typedef enum int unsigned {
    C_FRAMES, C_ECC1, C_ECC2, C_CRC, C_WC, C_UNSUP, C_FSYNC, C_FLEVEL, C_FLEVEL1, C_SOT,
    C_SOTSYNC, C_FNUM, C_RES, C_WCALIGN, C_GSP, C_STOP, C_N
  } case_e;

  csi2rx_isr_vseq isr;

  function new(string name, uvm_component parent);
    super.new(name, parent);
  endfunction

  virtual task test_body();
    wait (rst_checked);
    isr     = csi2rx_isr_vseq::type_id::create("isr");
    isr.env = env;
    bring_up('0, 1'b0);
    // Flags of the bring-up, stop_state among them.
    service(1'b1, '0, "bring-up");

    `uvm_info("IRQ_TEST", "IRQ_ENABLE 0: flags polled", UVM_LOW)
    for (int c = 0; c < int'(C_N); c++) run_case(case_e'(c), 1'b1);

    `uvm_info("IRQ_TEST", "IRQ_ENABLE all 1: routine on csi2_irq", UVM_LOW)
    wr(env.ral.irq_enable, 32'h00FF_FFFF);
    for (int c = 0; c < int'(C_N); c++) run_case(case_e'(c), 1'b0);

    `uvm_info("IRQ_TEST", "GLOBAL_IRQ_ENABLE 0", UVM_LOW)
    wr(env.ral.global_irq_enable, 32'h0);
    run_case(C_CRC, 1'b1);
    run_case(C_SOT, 1'b1);
    wr(env.ral.global_irq_enable, 32'h1);

    clear_held();
    saturation();
    soft_reset_cases();
  endtask

  // ------------------------------------------------------------------------------------------
  // Cases
  // ------------------------------------------------------------------------------------------

  local task run_case(case_e c, bit poll);
    logic [23:0] req;
    string       name = c.name();
    `uvm_info("IRQ_TEST", {"case ", name}, UVM_MEDIUM)
    send_case(c, req);
    #(3000.0);
    service(poll, req, name);
  endtask

  local task send_case(case_e c, output logic [23:0] req);
    csi2_pkt     p;
    int unsigned lane_last = lanes - 1;
    req = '0;
    case (c)
      C_FRAMES: begin
        frame(frame_h);
        frame(frame_h);
        req[15] = 1'b1;
      end
      C_ECC1: begin
        p = csi2_short_pkt(2'd0, 6'h08, 16'($urandom()));
        p.hdr_flip = 32'd1 << $urandom_range(23);
        send(p);
        req[5] = 1'b1;
      end
      C_ECC2: begin
        p = null_pkt(16);
        p.hdr_flip = 32'h0000_0101;
        send(p);
        req[6] = 1'b1;
      end
      C_CRC: begin
        p = null_pkt(16);
        p.crc_xor = 16'h0001;
        send(p);
        req[4] = 1'b1;
      end
      C_WC: begin
        p = null_pkt(32 * lanes + 64);
        p.trunc = 32 * lanes + 16;
        send(p);
        req[8] = 1'b1;
      end
      C_UNSUP: begin
        send(csi2_long_pkt(2'd0, 6'h24, rand_bytes(12)));
        req[7] = 1'b1;
      end
      C_FSYNC: begin
        send(csi2_short_pkt(2'd0, CSI2_DT_FE, 16'd0));
        send(csi2_short_pkt(2'd1, CSI2_DT_FE, 16'd0));
        req[1] = 1'b1;
        req[3] = 1'b1;
      end
      C_FLEVEL: begin
        frame(frame_h, 1);
        req[0] = 1'b1;
        req[4] = 1'b1;
      end
      C_FLEVEL1: begin
        csi2_pkt q [$];
        hdr_pkts(q, 1'b0);
        foreach (q[i])
          if (q[i].vc == 2'd1 && !q[i].is_short()) begin
            q[i].crc_xor = 16'h0001;
            break;
          end
        send_all(q);
        req[2] = 1'b1;
        req[4] = 1'b1;
      end
      C_SOT: begin
        send(csi2_short_pkt(2'd0, 6'h09, 16'($urandom())), 4'b0001);
        req[9] = 1'b1;
      end
      C_SOTSYNC: begin
        send(csi2_short_pkt(2'd0, 6'h0A, 16'($urandom())), '0, 4'(1 << lane_last));
        req[10] = 1'b1;
        req[19] = 1'b1;
      end
      C_FNUM: begin
        fnum += 16'd2;
        frame(frame_h);
        req[23] = 1'b1;
      end
      C_RES: begin
        frame(frame_h - 1);
        req[20] = 1'b1;
      end
      C_WCALIGN: begin
        frame(frame_h, -1, 3);
        req[20] = 1'b1;
        req[21] = 1'b1;
      end
      C_GSP: begin
        drain_gsp();
        repeat (env.cfg.dut.sp_fifo_depth + 1)
          send(csi2_short_pkt(2'd0, 6'h0B, 16'($urandom())));
        req[13] = 1'b1;
      end
      C_STOP: begin
        clock(1'b0);
        clock(1'b1);
        req[11] = 1'b1;
      end
      default: ;
    endcase
    if (c == C_GSP) begin
      #(3000.0);
      drain_gsp();
    end
  endtask

  // Routine of MAS 9.2; the flags of req must be among those it serviced.
  local task service(bit poll, logic [23:0] req, string what);
    isr.poll = poll;
    isr.start(null);
    if (!poll && req != '0 && !isr.irq_seen) begin
      fail($sformatf("%s: csi2_irq not raised", what));
    end
    if ((isr.serviced & req) != req) begin
      fail($sformatf("%s: IRQ_STATUS 0x%06h, flags 0x%06h expected", what, isr.serviced, req));
    end
    else
      `uvm_info("IRQ_TEST", $sformatf("%s: IRQ_STATUS 0x%06h in %0d entries", what,
                                      isr.serviced, isr.entries), UVM_MEDIUM)
  endtask

  // ------------------------------------------------------------------------------------------
  // Clear held in ST_BWAIT
  // ------------------------------------------------------------------------------------------

  // errsoths on every byte of a long burst sets sot_error again and again; each write of 1 to
  // it is held until the bit reads 0 or for IRQ_CLR_TIMEOUT cycles.
  local task clear_held();
    csi2_pkt p = null_pkt(1024 * lanes);
    `uvm_info("IRQ_TEST", "IRQ_STATUS.sot_error cleared during errsoths", UVM_LOW)
    fork
      send(p, '0, '0, 4'b0001);
      begin
        #(1500.0);
        repeat (8) begin
          wr(env.ral.irq_status, 32'h0000_0200);
          #(200.0);
        end
      end
    join
    #(3000.0);
    service(1'b0, 24'h00_0200, "clear during errsoths");
  endtask

  // ------------------------------------------------------------------------------------------
  // Counter limits
  // ------------------------------------------------------------------------------------------

  local task saturation();
    logic [23:0] req;
    `uvm_info("IRQ_TEST", "counters preset near their maximum", UVM_LOW)
    tap_vif.preset(CSI2RX_PRESET_ECC_1BIT, 64'hFFFE);
    tap_vif.preset(CSI2RX_PRESET_ECC_2BIT, 64'hFFFF);
    send_case(C_ECC1, req);
    send_case(C_ECC1, req);
    send_case(C_ECC2, req);
    #(3000.0);
    expect_reg(env.ral.ecc_error_count, 32'hFFFF_FFFF, "ECC counts at their maximum");

    tap_vif.preset(CSI2RX_PRESET_CRC, 64'hFFFF_FFFE);
    send_case(C_CRC, req);
    send_case(C_CRC, req);
    #(3000.0);
    expect_reg(env.ral.crc_error_count, 32'hFFFF_FFFF, "CRC count at its maximum");

    tap_vif.preset(CSI2RX_PRESET_LANE_ABORT, 64'hFFFF);
    send_case(C_SOTSYNC, req);
    #(3000.0);
    expect_reg(env.ral.lane_abort_count, 32'h0000_FFFF, "lane abort count at its maximum");

    // A frame with an error is dropped; its capture ends at the next Frame Start.
    tap_vif.preset(CSI2RX_PRESET_FRAME_DROP, 64'hFFFF_FFFF);
    send_case(C_FLEVEL, req);
    send_case(C_FRAMES, req);
    #(3000.0);
    expect_reg(env.ral.frame_drop_count, 32'hFFFF_FFFF, "frame drop count at its maximum");

    tap_vif.preset(CSI2RX_PRESET_PACKET, 64'hFFFF_FFFF);
    send(null_pkt(8));
    #(3000.0);
    expect_reg(env.ral.packet_count, 32'h0, "PACKET_COUNT after its maximum");
    service(1'b0, '0, "counter limits");
  endtask

  // ------------------------------------------------------------------------------------------
  // soft_reset
  // ------------------------------------------------------------------------------------------

  local task soft_reset_cases();
    `uvm_info("IRQ_TEST", "soft_reset during a burst", UVM_LOW)
    fork
      send(null_pkt(1024 * lanes));
      begin
        #(1500.0);
        soft_reset(1'b1);
        #(1000.0);
        soft_reset(1'b0);
      end
    join
    #(3000.0);
    // MAS 9.2: IRQ_STATUS is cleared once more after the reset.
    wr(env.ral.irq_status, 32'h00FF_FFFF);
    expect_reg(env.ral.irq_status, 32'h0, "after soft_reset");

    `uvm_info("IRQ_TEST", "SoT error while soft_reset is 1", UVM_LOW)
    soft_reset(1'b1);
    send(csi2_short_pkt(2'd0, 6'h09, 16'd1), 4'b0001);
    #(500.0);
    soft_reset(1'b0);
    #(3000.0);
    expect_reg(env.ral.irq_status, 32'h0, "after a SoT error in soft reset");
    expect_reg(env.ral.lane_status, stop_bits(vseq.lane_mask()), "after a SoT error in soft reset");

    `uvm_info("IRQ_TEST", "frames after soft_reset", UVM_LOW)
    run_case(C_FRAMES, 1'b0);
    run_case(C_CRC, 1'b0);
  endtask

endclass
