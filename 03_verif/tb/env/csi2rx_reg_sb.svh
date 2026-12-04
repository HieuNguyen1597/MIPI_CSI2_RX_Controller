// File        : csi2rx_reg_sb.svh
// Description : reg_sb: keeps the register model up to date from the AXI4-Lite transactions seen by
//               the monitor and checks every response:
//               - OKAY inside 0x00 to 0xFF, DECERR above, with read data 0 above 0xFF and at the
//                 reserved offsets;
//               - reserved bits read 0; every field that only software or the build changes
//                 (RW, WO, constants, parameter read-backs, lanes not built) reads its predicted
//                 value;
//               - status values of the core, when irq_checker is connected: IRQ_STATUS bit by bit,
//                 the counters, FRAME_COUNT, ERROR_CAPTURE, the overflow flags of BUFFER_STATUS,
//                 TIMESTAMP_LO, GENERIC_SHORT_PACKET and the DMA status (DMA_STATUS,
//                 BUFFER_OWNERSHIP, FRAME_ID, BUFFER_ERROR_INFO, AXI_FAULT_TRACE, AXI_FAULT_ADDR,
//                 AXI_ERROR_COUNT) read a value the core held from read_ns
//                 before the read address to the read data; TIMESTAMP_HI reads the upper half of
//                 the value of the last TIMESTAMP_LO read. A read of GENERIC_SHORT_PACKET that
//                 returns an entry pops it in csi2rx_ctrl_model, and the next read is compared with
//                 the values after that pop. When no burst is in progress, the entry also equals
//                 the head of the FIFO in the model, and the SoT error flags of LANE_STATUS and the
//                 abort cause, deskew_burst_seen and abort_lane_sync_seen of LANE_ALIGN_STATUS
//                 equal the model.
//               Writes only update the model while resetn is high, as the Register File ignores
//               them in reset. resetn and a write of 1 to CORE_CONFIG.full_reset return the
//               model to its reset values.

class csi2rx_reg_sb extends uvm_subscriber #(axil_item);

  `uvm_component_utils(csi2rx_reg_sb)

  csi2rx_reg_block   ral;
  virtual clk_rst_if crst;
  csi2rx_irq_checker chk;       // null: status values are not compared
  csi2rx_ctrl_model  model;
  realtime           read_ns  = 500.0;
  realtime           quiet_ns = 2000.0;   // settling time of status after an event
  // Self-check: in the next fault register reads, bit 0 of the first field compared is
  // expected inverted.
  int unsigned       fault;

  local int unsigned n_rd, n_wr, n_err, n_status;
  local realtime     t_rst;               // last release of resetn or soft_reset
  local bit          shadow_ok;
  local logic [31:0] shadow_hi;
  local bit          gsp_pend;            // the last read of GENERIC_SHORT_PACKET popped an entry
  local int unsigned gsp_pops;
  local realtime     gsp_lo;

  function new(string name, uvm_component parent);
    super.new(name, parent);
  endfunction

  task run_phase(uvm_phase phase);
    forever begin
      @(negedge crst.resetn);
      ral.reset();
      shadow_ok = 1'b0;
      gsp_pend  = 1'b0;
      gsp_lo    = 0.0;
      @(posedge crst.resetn);
      t_rst = $realtime;
    end
  endtask

  // The register at a byte address, or null for a reserved offset and above 0xFF.
  function csi2rx_reg reg_at(logic [11:0] addr);
    csi2rx_reg rg;
    if (addr >= 12'h100) return null;
    void'($cast(rg, ral.default_map.get_reg_by_offset({addr[11:2], 2'b00})));
    return rg;
  endfunction

  function void write(axil_item t);
    csi2rx_reg  rg  = reg_at(t.addr);
    logic [1:0] exp = (t.addr >= 12'h100) ? AXIL_DECERR : AXIL_OKAY;
    if (t.resp !== exp)
      fail($sformatf("%s: response %b, expected %b", t.convert2string(), t.resp, exp));
    if (t.kind == AXIL_WRITE) begin
      n_wr++;
      if (rg != null && crst.resetn === 1'b1) predict_write(rg, t.data, t.strb);
    end
    else begin
      n_rd++;
      if (rg == null) begin
        if (t.data !== '0) fail($sformatf("%s: expected 0", t.convert2string()));
      end
      else begin
        compare(rg, t);
        if (chk != null && t.resp === AXIL_OKAY) status(rg, t);
        predict(rg, t.data, UVM_PREDICT_READ);
      end
    end
  endfunction

  local function void predict_write(csi2rx_reg rg, logic [31:0] data, logic [3:0] strb);
    logic [31:0]   mask;
    uvm_reg_data_t v;
    bit            sr_q = (ral.core_config.soft_reset.get_mirrored_value() == 1);
    for (int i = 0; i < 4; i++) mask[8*i +: 8] = {8{strb[i]}};
    // A write-1-to-clear register clears the bits written with 1; elsewhere the bytes not
    // selected keep their value.
    if (rg.access == "RW1C") v = data & mask;
    else                     v = (rg.get_mirrored_value() & ~mask) | (data & mask);
    predict(rg, v, UVM_PREDICT_WRITE);
    if (rg == ral.core_config && sr_q && ral.core_config.soft_reset.get_mirrored_value() == 0)
      t_rst = $realtime;
    if (rg == ral.core_config && mask[2] && data[2] === 1'b1) begin
      `uvm_info("REG_SB", "CORE_CONFIG.full_reset: register model back to reset values", UVM_MEDIUM)
      ral.reset();
    end
  endfunction

  local function void compare(csi2rx_reg rg, axil_item t);
    uvm_reg_field f[$];
    if ((t.data & rg.reserved_mask) !== '0)
      fail($sformatf("%s: reserved bits 0x%08h read 1", t.convert2string(),
                     t.data & rg.reserved_mask));
    rg.get_fields(f);
    foreach (f[i]) begin
      uvm_reg_data_t got, exp;
      if (f[i].is_volatile()) continue;
      got = (t.data >> f[i].get_lsb_pos()) & ((64'd1 << f[i].get_n_bits()) - 1);
      exp = f[i].get_mirrored_value();
      if (fault != 0) begin
        fault--;
        exp ^= 1;
      end
      if (got !== exp)
        fail($sformatf("%s: %s.%s = 0x%0h, expected 0x%0h", t.convert2string(),
                       rg.get_name(), f[i].get_name(), got, exp));
    end
  endfunction

  // ------------------------------------------------------------------------------------------
  // Status values
  // ------------------------------------------------------------------------------------------

  local function void status(csi2rx_reg rg, axil_item t);
    realtime t0    = t.t_req - read_ns;
    realtime t1    = $realtime;
    bit      quiet = !model.in_burst() && t.t_req > t_rst + quiet_ns;
    uvm_reg  regs [$] = '{ral.irq_status, ral.ecc_error_count, ral.crc_error_count,
                          ral.frame_drop_count, ral.lane_abort_count, ral.packet_count,
                          ral.frame_count, ral.error_capture, ral.buffer_status, ral.timestamp_lo,
                          ral.timestamp_hi, ral.generic_short_packet, ral.lane_status,
                          ral.lane_align_status, ral.dma_status, ral.buffer_ownership,
                          ral.frame_id, ral.buffer_error_info, ral.axi_fault_trace,
                          ral.axi_fault_addr, ral.axi_error_count};
    uvm_reg  hit [$]  = regs.find_first(x) with (x == rg);
    // A status register reads 0 until its first snapshot after reset.
    if (hit.size() == 0 || (t.data == '0 && t.t_req < t_rst + quiet_ns)) return;
    n_status++;
    if (rg == ral.lane_align_status && quiet && model.deskew_t + quiet_ns < t.t_req &&
        t.data[6] !== model.deskew_seen)
      fail($sformatf("%s: expected deskew_burst_seen %b", t.convert2string(),
                     model.deskew_seen));
    if (rg == ral.irq_status) begin
      for (int b = 0; b < 24; b++)
        if (!chk.held(TAP_IRQ, 64'(t.data), 64'd1 << b, t0, t1))
          fail($sformatf("%s: IRQ_STATUS.%s = %b, not held by the core", t.convert2string(),
                         CSI2RX_IRQ_NAME[b], t.data[b]));
    end
    else if (rg == ral.ecc_error_count)  void'(seen(TAP_ECC, t, t0, t1));
    else if (rg == ral.crc_error_count)  void'(seen(TAP_CRC, t, t0, t1));
    else if (rg == ral.frame_drop_count) void'(seen(TAP_DROP, t, t0, t1));
    else if (rg == ral.lane_abort_count) void'(seen(TAP_LABORT, t, t0, t1));
    else if (rg == ral.packet_count)     void'(seen(TAP_PACKET, t, t0, t1));
    else if (rg == ral.frame_count)      void'(seen(TAP_FCOUNT, t, t0, t1));
    else if (rg == ral.error_capture)    void'(seen(TAP_ECAP, t, t0, t1));
    else if (rg == ral.buffer_status) begin
      logic [63:0] v = 64'({t.data[18], t.data[19], t.data[17], t.data[16]});
      for (int b = 0; b < 4; b++)
        if (!chk.held(TAP_STICKY, v, 64'd1 << b, t0, t1))
          fail($sformatf("%s: overflow flag %0d not held by the core", t.convert2string(), b));
    end
    else if (rg == ral.dma_status)        void'(seen(TAP_DMA_STATUS, t, t0, t1));
    else if (rg == ral.buffer_ownership)  void'(seen(TAP_OWNERSHIP, t, t0, t1));
    else if (rg == ral.frame_id)          void'(seen(TAP_FRAME_ID, t, t0, t1));
    else if (rg == ral.buffer_error_info) void'(seen(TAP_BUF_ERR, t, t0, t1));
    else if (rg == ral.axi_fault_trace)   void'(seen(TAP_AXI_TRACE, t, t0, t1));
    else if (rg == ral.axi_fault_addr)    void'(seen(TAP_AXI_ADDR, t, t0, t1));
    else if (rg == ral.axi_error_count)   void'(seen(TAP_AXI_COUNT, t, t0, t1));
    else if (rg == ral.timestamp_lo) begin
      if (seen(TAP_TS, t, t0, t1)) begin
        shadow_hi = chk.held_value(TAP_TS, 64'(t.data), 64'hFFFF_FFFF, t0, t1) >> 32;
        shadow_ok = 1'b1;
      end
    end
    else if (rg == ral.timestamp_hi) begin
      if (shadow_ok && t.data !== shadow_hi)
        fail($sformatf("%s: expected 0x%08h, the upper half at the last TIMESTAMP_LO read",
                       t.convert2string(), shadow_hi));
    end
    else if (rg == ral.generic_short_packet) gsp(t, t0, t1, quiet);
    else if (rg == ral.lane_status && quiet && model.lane_t + quiet_ns < t.t_req) lane(t);
    else if (rg == ral.lane_align_status && quiet && model.abort_seen &&
             model.abort_t + quiet_ns < t.t_req) begin
      bit cause_ok = model.abort_either ? (t.data[5:3] inside {3'b010, 3'b100, 3'b110})
                                        : (t.data[5:3] === model.abort_cause);
      if (!cause_ok || t.data[11:8] !== model.abort_synced)
        fail($sformatf("%s: expected abort cause %s and abort_lane_sync_seen %b",
                       t.convert2string(), model.abort_either ? "fifo_full or unarmed" :
                       $sformatf("%b", model.abort_cause), model.abort_synced));
    end
    else if (rg == ral.lane_align_status && quiet && !model.abort_seen && t.data[5:3] !== 3'b0)
      fail($sformatf("%s: abort cause with no lane abort", t.convert2string()));
  endfunction

  local function bit seen(csi2rx_tap_e k, axil_item t, realtime t0, realtime t1);
    if (chk.held(k, 64'(t.data), 64'hFFFF_FFFF, t0, t1)) return 1'b1;
    fail($sformatf("%s: value not held by the core from %0.3f to %0.3f us", t.convert2string(),
                   t0 / 1000.0, t1 / 1000.0));
    return 1'b0;
  endfunction

  // The read after a pop waits for a snapshot taken after it.
  local function void gsp(axil_item t, realtime t0, realtime t1, bit quiet);
    if (gsp_pend && chk.n_pops != gsp_pops) gsp_lo = chk.t_pop;
    if (gsp_pend && chk.n_pops == gsp_pops)
      fail($sformatf("%s: no pop after the previous read", t.convert2string()));
    if (gsp_lo > t0) t0 = gsp_lo;
    void'(seen(TAP_GSP, t, t0, t1));
    if (quiet && model.gsp_t + quiet_ns < t.t_req) begin
      logic [23:0] head = (model.gsp_q.size() != 0) ? model.gsp_q[0] : '0;
      if (t.data[23:0] !== head)
        fail($sformatf("%s: expected FIFO head 0x%06h", t.convert2string(), head));
    end
    gsp_pend = (t.data != '0);
    gsp_pops = chk.n_pops;
    if (gsp_pend) model.gsp_pop();
  endfunction

  local function void lane(axil_item t);
    for (int x = 0; x < 4; x++) begin
      logic got_sot  = t.data[8 * x + 1];
      logic got_sync = t.data[8 * x + 2];
      if (!model.lane_sot_may[x] && got_sot !== model.lane_sot[x])
        fail($sformatf("%s: lane%0d_sot_error %b, expected %b", t.convert2string(), x, got_sot,
                       model.lane_sot[x]));
      if (got_sync !== model.lane_sync[x])
        fail($sformatf("%s: lane%0d_sot_sync_error %b, expected %b", t.convert2string(), x,
                       got_sync, model.lane_sync[x]));
    end
  endfunction

  // ------------------------------------------------------------------------------------------

  local function void predict(uvm_reg rg, uvm_reg_data_t v, uvm_predict_e kind);
    uvm_reg_item rw = new("reg_sb");
    rw.element      = rg;
    rw.element_kind = UVM_REG;
    rw.kind         = (kind == UVM_PREDICT_WRITE) ? UVM_WRITE : UVM_READ;
    rw.value        = new[1];
    rw.value[0]     = v;
    rw.path         = UVM_FRONTDOOR;
    rw.map          = ral.default_map;
    rw.status       = UVM_IS_OK;
    rg.do_predict(rw, kind);
  endfunction

  local function void fail(string msg);
    n_err++;
    `uvm_error("REG_SB", msg)
  endfunction

  function void report_phase(uvm_phase phase);
    `uvm_info("REG_SB", $sformatf("%0d reads (%0d status) and %0d writes checked, %0d errors",
                                  n_rd, n_status, n_wr, n_err), UVM_LOW)
  endfunction

endclass
