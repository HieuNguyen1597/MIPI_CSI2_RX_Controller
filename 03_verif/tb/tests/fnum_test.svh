// File        : fnum_test.svh
// Description : Frame number check, in PPI mode on +LANES lanes, with the stream and DMA paths
//               disabled. Each Frame Start of a channel is compared with the last frame number
//               of that channel plus one, modulo 2^16; 0 and 1 are exempt. Each frame below sets
//               frame_num_seq_err or leaves it clear as noted:
//               - VC0: numbers that advance, skip, repeat, go back, and wrap from 0xFFFF; a
//                 number after 0 other than 1;
//               - VC1 in staggered HDR captures, checked apart from VC0;
//               - fnum_check_en = 0: no error for a jump;
//               - core_enable = 0 keeps the last numbers, soft_reset clears them.
//               The record field fnum_err is checked by the DMA tests.

class fnum_test extends ctrl_base_test;

  `uvm_component_utils(fnum_test)

  localparam logic [23:0] F_FNUM = 24'h80_0000;

  function new(string name, uvm_component parent);
    super.new(name, parent);
  endfunction

  virtual task test_body();
    wait (rst_checked);
    bring_up('0, 1'b0);
    wr(env.ral.irq_status, 32'h00FF_FFFF);

    `uvm_info("FNUM", "VC0", UVM_LOW)
    fr(16'd1, 0, "first frame, number 1");
    fr(16'd2, 0, "number 2");
    fr(16'd3, 0, "number 3");
    fr(16'd5, 1, "number 5 after 3");
    fr(16'd6, 0, "number 6");
    fr(16'd6, 1, "number 6 again");
    fr(16'd4, 1, "number 4 after 6");
    fr(16'd0, 0, "number 0");
    fr(16'd2, 1, "number 2 after 0");
    fr(16'd3, 0, "number 3 after 2");
    fr(16'hFFFE, 1, "number 0xFFFE after 3");
    fr(16'hFFFF, 0, "number 0xFFFF");
    fr(16'd2, 1, "number 2 after 0xFFFF");
    fr(16'hFFFF, 1, "number 0xFFFF after 2");
    fr(16'd0, 0, "number 0 after 0xFFFF");
    fr(16'd1, 0, "number 1 after 0");
    fr(16'd1, 0, "number 1 again");
    fr(16'd2, 0, "number 2 after 1");

    `uvm_info("FNUM", "VC1 in staggered HDR captures", UVM_LOW)
    hdr(16'd3, 16'd1, 0, "VC0 3, VC1 1");
    hdr(16'd4, 16'd2, 0, "VC0 4, VC1 2");
    hdr(16'd5, 16'd4, 1, "VC0 5, VC1 4 after 2");
    hdr(16'd9, 16'd5, 1, "VC0 9 after 5, VC1 5");
    hdr(16'd10, 16'd6, 0, "VC0 10, VC1 6");

    `uvm_info("FNUM", "fnum_check_en = 0", UVM_LOW)
    check_en(1'b0);
    fr(16'd40, 0, "number 40 after 10 with the check off");
    fr(16'd12, 0, "number 12 after 40 with the check off");
    check_en(1'b1);
    fr(16'd13, 0, "number 13 after 12 with the check on again");

    `uvm_info("FNUM", "core_enable = 0 and soft_reset", UVM_LOW)
    core_enable(1'b0);
    #(2000.0);
    core_enable(1'b1);
    fr(16'd14, 0, "number 14 after core_enable = 0");
    soft_reset_pulse();
    wr(env.ral.irq_status, 32'h00FF_FFFF);
    fr(16'd15, 1, "number 15 after soft_reset");
    fr(16'd1, 0, "number 1 after soft_reset");
    fr(16'd2, 0, "number 2 after 1");
  endtask

  // Linear frame on VC0 with frame number n.
  local task fr(logic [15:0] n, bit err, string what);
    csi2_pkt q [$];
    fnum = n - 16'd1;
    frame_pkts(q, 2'd0);
    send_all(q);
    flags(err ? F_FNUM : '0, err ? '0 : F_FNUM, what);
  endtask

  local task hdr(logic [15:0] n0, logic [15:0] n1, bit err, string what);
    csi2_pkt q [$];
    fnum  = n0 - 16'd1;
    fnum1 = n1 - 16'd1;
    hdr_pkts(q, 1'b0);
    send_all(q);
    flags(err ? F_FNUM : '0, err ? '0 : F_FNUM, what);
  endtask

  local task check_en(bit en);
    env.ral.metadata_dt_config.fnum_check_en.set(en);
    wr(env.ral.metadata_dt_config, env.ral.metadata_dt_config.get());
    #(1000.0);
  endtask

endclass
