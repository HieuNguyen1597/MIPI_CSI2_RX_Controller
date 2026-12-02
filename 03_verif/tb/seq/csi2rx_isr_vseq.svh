// File        : csi2rx_isr_vseq.svh
// Description : Interrupt service routine of MAS 9.2. Waits up to wait_ns for csi2_irq, or with
//               poll set reads IRQ_STATUS at once; then reads IRQ_STATUS, writes the value read
//               back, and reads the registers that serve each flag read as 1 (TIMESTAMP_LO before
//               TIMESTAMP_HI). It enters again while csi2_irq is high, at most max_entries
//               times. The register values are compared by reg_sb.
//               Results: serviced, the OR of every IRQ_STATUS read; entries, the number of
//               entries; irq_seen, csi2_irq was high on entry.

class csi2rx_isr_vseq extends csi2rx_base_vseq;

  `uvm_object_utils(csi2rx_isr_vseq)

  bit          poll        = 1'b0;
  realtime     wait_ns     = 20_000.0;
  int unsigned max_entries = 8;

  logic [23:0] serviced;
  int unsigned entries;
  bit          irq_seen;

  function new(string name = "csi2rx_isr_vseq");
    super.new(name);
  endfunction

  task body();
    virtual irq_if irq = env.irq_chk.irq;
    serviced = '0;
    entries  = 0;
    irq_seen = 1'b0;
    if (!poll)
      fork
        wait (irq.irq === 1'b1);
        #(wait_ns);
      join_any
    disable fork;
    irq_seen = (irq.irq === 1'b1);
    if (!poll && !irq_seen) return;
    while (entries < max_entries) begin
      uvm_reg_data_t v;
      entries++;
      rd(ral.irq_status, v);
      if (v[23:0] == '0) break;
      wr(ral.irq_status, v[23:0]);
      serviced |= v[23:0];
      service(v[23:0]);
      // csi2_irq falls two sys_clk cycles after the clear strobe.
      #(100.0);
      if (irq.irq !== 1'b1) break;
    end
  endtask

  local task service(logic [23:0] s);
    uvm_reg        q [$];
    uvm_reg_data_t v;
    if ((s & 24'h00_000F) != '0) q.push_back(ral.error_capture);
    if ((s & 24'h00_0150) != '0) begin
      q.push_back(ral.crc_error_count);
      q.push_back(ral.ecc_error_count);
      q.push_back(ral.error_capture);
    end
    if (s[5]) q.push_back(ral.ecc_error_count);
    if (s[9] || s[10]) q.push_back(ral.lane_status);
    if (s[11]) q.push_back(ral.phy_status);
    if (s[12] || s[13]) q.push_back(ral.buffer_status);
    if (s[14]) begin
      q.push_back(ral.frame_drop_count);
      q.push_back(ral.frame_count);
    end
    if (s[15]) begin
      q.push_back(ral.vc0_image_info1);
      q.push_back(ral.vc0_image_info2);
      q.push_back(ral.vc1_image_info1);
      q.push_back(ral.vc1_image_info2);
      q.push_back(ral.embedded_data_info_vc0);
      q.push_back(ral.embedded_data_info_vc1);
      q.push_back(ral.timestamp_lo);
      q.push_back(ral.timestamp_hi);
    end
    if (s[16] || s[17]) begin
      q.push_back(ral.buffer_ownership);
      q.push_back(ral.frame_id);
      q.push_back(ral.buffer_error_info);
    end
    if (s[18]) begin
      q.push_back(ral.axi_fault_trace);
      q.push_back(ral.axi_fault_addr);
      q.push_back(ral.axi_error_count);
    end
    if (s[19]) begin
      q.push_back(ral.lane_align_status);
      q.push_back(ral.lane_abort_count);
      q.push_back(ral.error_capture);
    end
    if (s[20]) begin
      q.push_back(ral.vc0_image_info2);
      q.push_back(ral.vc1_image_info2);
    end
    // Each register once, in the order above.
    for (int i = 0; i < q.size(); i++) begin
      bit dup = 1'b0;
      for (int j = 0; j < i; j++) if (q[j] == q[i]) dup = 1'b1;
      if (!dup) rd(q[i], v);
    end
  endtask

endclass
