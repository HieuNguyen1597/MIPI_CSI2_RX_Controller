// File        : short_pkt_test.svh
// Description : Generic short packet FIFO, in PPI mode on +LANES lanes. After the bring-up:
//               - GENERIC_SHORT_PACKET reads 0 when the FIFO is empty;
//               - FIFO depth - 1 entries of Data Types 0x08 to 0x0F on VC0 and VC1 are read back
//                 in order, CORE_STATUS showing sp_fifo_not_empty; each read removes the head, and
//                 reads follow each other with no gap, so each one waits for the FIFO to show the
//                 removal of the previous entry;
//               - FIFO depth + 2 packets: the first FIFO depth entries are kept, the others are
//                 dropped with IRQ_STATUS.buffer_overflow and BUFFER_STATUS.sp_fifo_overflow, and
//                 CORE_STATUS shows sp_fifo_full;
//               - soft_reset clears sp_fifo_overflow and empties the FIFO.
//               reg_sb also compares each entry with the core and with the control model.

class short_pkt_test extends ctrl_base_test;

  `uvm_component_utils(short_pkt_test)

  local logic [23:0] sent [$];

  function new(string name, uvm_component parent);
    super.new(name, parent);
  endfunction

  virtual task test_body();
    int unsigned depth;
    wait (rst_checked);
    depth = env.cfg.dut.sp_fifo_depth;
    bring_up('0, 1'b0);
    wr(env.ral.irq_status, 32'h00FF_FFFF);
    expect_reg(env.ral.generic_short_packet, 32'h0, "with the FIFO empty");

    `uvm_info("SHORT_PKT", "entries read back in order", UVM_LOW)
    for (int k = 0; k < int'(depth) - 1; k++) push(2'(k % 2), 6'(8 + k % 8));
    #(2000.0);
    expect_reg(env.ral.core_status, 32'h4, "with entries in the FIFO", 32'hC);
    read_back(depth - 1);
    expect_reg(env.ral.core_status, 32'h0, "with the FIFO emptied", 32'hC);

    `uvm_info("SHORT_PKT", $sformatf("FIFO overflow: %0d packets", depth + 2), UVM_LOW)
    for (int k = 0; k < int'(depth) + 2; k++) push(2'd0, 6'(8 + k % 8));
    #(2000.0);
    expect_reg(env.ral.core_status, 32'hC, "with the FIFO full", 32'hC);
    expect_reg(env.ral.irq_status, 32'h2000, "after the overflow");
    expect_reg(env.ral.buffer_status, 32'h0002_0000, "after the overflow", 32'h000F_0000);
    sent = sent[0:depth - 1];
    read_back(depth);
    expect_reg(env.ral.buffer_status, 32'h0002_0000, "after the FIFO is emptied", 32'h000F_0000);

    `uvm_info("SHORT_PKT", "soft_reset with entries in the FIFO", UVM_LOW)
    for (int k = 0; k < 3; k++) push(2'd1, 6'h0C);
    #(2000.0);
    soft_reset(1'b1);
    #(500.0);
    soft_reset(1'b0);
    #(2000.0);
    sent.delete();
    expect_reg(env.ral.buffer_status, 32'h0, "after soft_reset", 32'h000F_0000);
    expect_reg(env.ral.generic_short_packet, 32'h0, "after soft_reset");
    expect_reg(env.ral.core_status, 32'h0, "after soft_reset", 32'hC);
  endtask

  local task push(logic [1:0] vc, logic [5:0] dt);
    logic [15:0] data = 16'($urandom());
    send(csi2_short_pkt(vc, dt, data));
    sent.push_back({data, vc, dt});
  endtask

  // n reads back to back, then one read of the empty FIFO.
  local task read_back(int unsigned n);
    uvm_reg_data_t v;
    for (int unsigned k = 0; k < n; k++) begin
      logic [23:0] exp = sent.pop_front();
      rd(env.ral.generic_short_packet, v);
      if (v[31:0] !== {8'd0, exp})
        fail($sformatf("GENERIC_SHORT_PACKET entry %0d 0x%08h, expected 0x%08h", k, v, exp));
    end
    expect_reg(env.ral.generic_short_packet, 32'h0, "after the last entry");
  endtask

endclass
