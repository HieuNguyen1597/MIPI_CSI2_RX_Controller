// File        : selfcheck_test.svh
// Description : Self-check of the testbench, in PPI mode: one fault, chosen by +FAULT=<name>,
//               is put into the expected or observed values of one checker, never into the DUT,
//               and that checker must report it. Every UVM_ERROR is turned into a UVM_INFO
//               marked [CAUGHT] and counted by message identifier; the test passes when the
//               checker of the fault has caught it at least once. Errors of other checkers that
//               follow from the same fault are listed and allowed.
//                 PPI_BYTE      ppi_checker, one byte sent         PPI_CHK
//                 STREAM_PIX    stream_sb, one expected pixel       STREAM_SB
//                 AXIS_VALID    axis monitor, TVALID before TREADY  AXIS_MON
//                 AXIL_RESP     axil_checker, one BRESP             AXIL_CHK
//                 MEM_BYTE      mem_sb, one expected byte           MEM_SB
//                 AXI_BURST     axi_checker, the burst length limit AXI_CHK
//                 REG_READ      reg_sb, one expected field          REG_SB
//                 IRQ_EVENT     irq_checker, frame_received missing IRQ_CHK
//                 FRAME_COUNT   irq_checker, capture end missing    IRQ_CHK
//                 RST_WIDTH     reset check, phy_core_rst width     RST
//                 KNOWN_ANSWER  CRC known answer of csi2_pkt        CSI2_PKT
//               Traffic: two frames of 64 x 4 RAW10 on the stream and DMA paths, with TREADY
//               stalling, a register write and a register read.

class csi2rx_fault_catcher extends uvm_report_catcher;

  int unsigned n_caught [string];
  string       msgs [string][$];   // the first 20 messages of each identifier

  function new(string name = "csi2rx_fault_catcher");
    super.new(name);
  endfunction

  function action_e catch();
    string id = get_id();
    if (get_severity() != UVM_ERROR || id == "SELFCHECK") return THROW;
    if (!n_caught.exists(id)) n_caught[id] = 0;
    if (n_caught[id] < 20) msgs[id].push_back(get_message());
    n_caught[id]++;
    set_severity(UVM_INFO);
    set_message({"[CAUGHT] ", get_message()});
    return THROW;
  endfunction

endclass

class selfcheck_test extends dma_base_test;

  `uvm_component_utils(selfcheck_test)

  local string               fault = "";
  local string               target;
  local string               text;     // part of the message the target must contain
  local csi2rx_fault_catcher catcher;

  function new(string name, uvm_component parent);
    super.new(name, parent);
  endfunction

  function void build_phase(uvm_phase phase);
    super.build_phase(phase);
    void'($value$plusargs("FAULT=%s", fault));
    case (fault)
      "PPI_BYTE":     target = "PPI_CHK";
      "STREAM_PIX":   target = "STREAM_SB";
      "AXIS_VALID":   target = "AXIS_MON";
      "AXIL_RESP":    target = "AXIL_CHK";
      "MEM_BYTE":     target = "MEM_SB";
      "AXI_BURST":    target = "AXI_CHK";
      "REG_READ":     target = "REG_SB";
      "IRQ_EVENT":    begin target = "IRQ_CHK"; text = "frame_received"; end
      "FRAME_COUNT":  begin target = "IRQ_CHK"; text = "capture end"; end
      "RST_WIDTH":    target = "RST";
      "KNOWN_ANSWER": target = "CSI2_PKT";
      default: `uvm_fatal("SELFCHECK", {"+FAULT must name a fault of the test description, not '",
                                        fault, "'"})
    endcase
    fault_known = (fault == "KNOWN_ANSWER");
    fault_rst   = (fault == "RST_WIDTH");
    catcher     = new("catcher");
    uvm_report_cb::add(null, catcher);
  endfunction

  virtual task test_body();
    axis_pkg::axis_sink sink = env.axis.sink;
    uvm_reg_data_t      v;
    wait (rst_checked);
    case (fault)
      "PPI_BYTE":    env.ppi_chk.fault        = 1;
      "STREAM_PIX":  env.stream_sb.fault      = 1;
      "AXIS_VALID":  env.axis.mon.fault       = 1;
      "AXIL_RESP":   env.axil.chk.fault       = 1;
      "MEM_BYTE":    env.dma.fault            = 1;
      "AXI_BURST":   env.axi_chk.fault        = 1;
      "REG_READ":    env.reg_sb.fault         = 1;
      "IRQ_EVENT":   env.ctrl_model.fault_id  = 15;
      "FRAME_COUNT": env.ctrl_model.fault_id  = CSI2RX_EV_CAPTURE;
      default: ;
    endcase
    `uvm_info("SELFCHECK", $sformatf("fault %s, to be caught by %s", fault, target), UVM_LOW)
    bring_up_dma();
    sink.high_max = 4;
    sink.low_max  = 4;
    sink.set_mode(axis_pkg::AXIS_READY_BURST);
    repeat (2) frame(frame_h);
    sink.set_mode(axis_pkg::AXIS_READY_ON);
    wr(env.ral.irq_enable, env.ral.irq_enable.get());
    rd(env.ral.core_config, v);
    finish();
  endtask

  function void report_phase(uvm_phase phase);
    foreach (catcher.n_caught[id])
      `uvm_info("SELFCHECK", $sformatf("%s: %0d errors caught, first: %s", id,
                                       catcher.n_caught[id], catcher.msgs[id][0]), UVM_LOW)
    if (!catcher.n_caught.exists(target))
      `uvm_error("SELFCHECK", $sformatf("fault %s not caught by %s", fault, target))
    else if (text != "" && !has_text())
      `uvm_error("SELFCHECK", $sformatf("fault %s: no error of %s names '%s'", fault, target,
                                        text))
    super.report_phase(phase);
  endfunction

  // One of the messages kept for the target contains text.
  local function bit has_text();
    string q [$] = catcher.msgs[target];
    foreach (q[k]) begin
      string m = q[k];
      for (int i = 0; i + text.len() <= m.len(); i++)
        if (m.substr(i, i + text.len() - 1) == text) return 1'b1;
    end
    return 1'b0;
  endfunction

endclass
