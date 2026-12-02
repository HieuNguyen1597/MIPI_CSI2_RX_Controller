// File        : axi_err_test.svh
// Description : Write error responses of the AXI4 memory (MAS 6.15, 9.3 Table 9-3), in PPI mode on
//               +LANES lanes, RAW10 frames of 64 x 4 on VC0 with metadata capture, stream path
//               enabled. The memory answers one burst of a frame with SLVERR or DECERR, chosen by
//               its address:
//               - a pixel burst (line 1) while the buffer is written;
//               - the embedded payload burst;
//               - the record burst, held on the bus by a memory stall until the next Frame Start
//                 has ended the capture, so that every line and the record are already queued
//                 (ST_DRAIN).
//               Each case runs with err_frame_policy 1, then 0. The DMA model predicts the abort
//               of the buffer (SW_OWNED_ERROR with buf_done_err, or free without notice),
//               axi_write_error, bufN_last_valid_line, AXI_FAULT_TRACE, AXI_FAULT_ADDR and
//               AXI_ERROR_COUNT; the three registers are read after each case. The stream path
//               delivers every frame and no capture is counted as dropped. Then:
//               - soft_reset clears AXI_FAULT_TRACE, AXI_FAULT_ADDR and AXI_ERROR_COUNT, and the
//                 next fault is held;
//               - both counts of AXI_ERROR_COUNT, loaded with 0xFFFE, stop at 0xFFFF.

class axi_err_test extends dma_base_test;

  `uvm_component_utils(axi_err_test)

  local int unsigned n0_resp, n0_abort, n0_drain;

  function new(string name, uvm_component parent);
    super.new(name, parent);
    meta_en = 1'b1;
  endfunction

  virtual task test_body();
    wait (rst_checked);
    bring_up_dma();
    for (int p = 1; p >= 0; p--) begin
      policy = p[0];
      `uvm_info("AXI_ERR", $sformatf("err_frame_policy %0d", policy), UVM_LOW)
      reconfigure();
      pixel_case(AXI4_SLVERR);
      pixel_case(AXI4_DECERR);
      emb_case(AXI4_DECERR);
      record_case(AXI4_SLVERR);
    end
    soft_reset_pulse();
    check_faults("after soft_reset");
    pixel_case(AXI4_DECERR);
    saturation();
    finish();
  endtask

  // The next burst starting in [off, off + len) of the RAW region (meta 0) or of the metadata
  // area of VC0 (meta 1) of the buffer the next capture claims is answered with resp.
  local function void inject(logic [1:0] resp, bit meta, longint unsigned off,
                             longint unsigned len);
    int              b  = env.dma.next_buf();
    longint unsigned lo = longint'((b == 1) ? buf1_addr : buf0_addr) + off +
                          (meta ? 2 * longint'(buf_size) : 0);
    n0_resp  = env.dma.n_resp_err;
    n0_abort = env.dma.n_aborted;
    n0_drain = env.dma.n_drain_err;
    cfg.mem.clear_rules();
    if (b < 0) fail("no free buffer for the next capture");
    else cfg.mem.add_rule(lo, lo + len - 1, resp);
  endfunction

  local function string resp_name(logic [1:0] resp);
    return (resp == AXI4_SLVERR) ? "SLVERR" : "DECERR";
  endfunction

  local task pixel_case(logic [1:0] resp);
    int unsigned stride = (line_bytes() + 7) / 8 * 8;
    inject(resp, 1'b0, stride, stride);
    frame(frame_h);
    case_end({resp_name(resp), " on a pixel burst"});
  endtask

  local task emb_case(logic [1:0] resp);
    inject(resp, 1'b1, 'h80, longint'(meta_size) - 'h80);
    emb_frame(frame_h, 1, 32);
    case_end({resp_name(resp), " on the embedded payload"});
  endtask

  // The stall covers the Frame End and the next Frame Start, which ends the capture.
  local task record_case(logic [1:0] resp);
    inject(resp, 1'b1, 0, 'h28);
    frame_head(frame_h);
    cfg.mem.stall(5000.0);
    send(csi2_short_pkt(2'd0, CSI2_DT_FE, fnum));
    frame_head(0);
    frame_tail(frame_h);
    case_end({resp_name(resp), " on the record"});
    if (env.dma.n_drain_err == n0_drain)
      fail("record answered before the capture had ended");
  endtask

  // The bursts of the case have been answered, the buffers are served and drained. One error
  // response and one aborted buffer are expected.
  local task case_end(string what);
    int unsigned n_resp, n_ab;
    string       late = "";
    frame(frame_h);
    if (cfg.mem.rules.size() != 0) fail({what, ": no burst answered with the error"});
    cfg.mem.clear_rules();
    settle();
    #(env.dma.drain_ns + 1000.0);
    n_resp = env.dma.n_resp_err - n0_resp;
    n_ab   = env.dma.n_aborted - n0_abort;
    if (env.dma.n_drain_err != n0_drain) late = " after the data was complete";
    `uvm_info("AXI_ERR", $sformatf("%s: %0d error responses, %0d buffers aborted%s", what, n_resp,
                                   n_ab, late), UVM_LOW)
    if (n_resp != 1 || n_ab != 1)
      fail($sformatf("%s: %0d error responses and %0d buffers aborted, expected 1 and 1", what,
                     n_resp, n_ab));
    check_faults(what);
    wr(env.ral.irq_status, 32'h00FF_FFFF);
  endtask

  local task check_faults(string when);
    expect_reg(env.ral.axi_fault_trace, env.dma.fault_trace, when);
    expect_reg(env.ral.axi_fault_addr, env.dma.fault_addr, when);
    expect_reg(env.ral.axi_error_count, {env.dma.decerr_cnt, env.dma.slverr_cnt}, when);
  endtask

  local task saturation();
    tap_vif.preset(CSI2RX_PRESET_SLVERR, 64'hFFFE);
    tap_vif.preset(CSI2RX_PRESET_DECERR, 64'hFFFE);
    env.dma.slverr_cnt = 16'hFFFE;
    env.dma.decerr_cnt = 16'hFFFE;
    repeat (2) pixel_case(AXI4_SLVERR);
    repeat (2) pixel_case(AXI4_DECERR);
    if (env.dma.slverr_cnt != 16'hFFFF || env.dma.decerr_cnt != 16'hFFFF)
      fail($sformatf("AXI_ERROR_COUNT predicted 0x%04h%04h, expected 0xFFFFFFFF",
                     env.dma.decerr_cnt, env.dma.slverr_cnt));
  endtask

endclass
