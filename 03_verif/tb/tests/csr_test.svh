// File        : csr_test.svh
// Description : Register map with no traffic on the link, in this order:
//               1. resetn held low, AXI4-Lite out of reset: every offset reads its reset value
//                  (CORE_STATUS.reset_in_progress reads 1);
//               2. after the release and the PHY reset that follows: the same values, PHY_STATUS
//                  following the PHY levels;
//               3. RW fields: 0, 1, 0x5/0xA and walking one, all 32 bits written; RO, RW1C and WO
//                  registers written with 1 and 0;
//               4. dphy_rst_req and full_reset: phy_core_rst pulse, reset_in_progress, and the
//                  register values after full_reset;
//               5. reserved offsets, address bits [1:0], 0x100 to 0xFFF (DECERR, no aliasing),
//                  every WSTRB value, and a write and a read of one register in the same cycle;
//               6. PPI mode: PHY_CONFIG bits of lanes not built are stored but do not reach the
//                  PHY, and LANE_STATUS shows only the lanes built.
//               reg_sb checks every response and the fields it can predict; this test checks the
//               fields driven by hardware against their idle values.
//               tpg_enable is never set, and full_reset and dphy_rst_req are written with 1 in
//               step 4 only.

class csr_test extends base_test;

  `uvm_component_utils(csr_test)

  csi2rx_reg_block ral;
  local csi2rx_reg regs[64];   // by word offset; null for a reserved offset
  local int unsigned n_checks;

  function new(string name, uvm_component parent);
    super.new(name, parent);
  endfunction

  // The test sets the stop-state levels itself (step 6), so the PPI driver leaves them alone.
  function void build_phase(uvm_phase phase);
    super.build_phase(phase);
    cfg.tx.phy_state = 1'b0;
  endfunction

  // resetn stays low: step 1 runs with only the AXI4-Lite interface out of reset.
  virtual task power_on_reset();
    clk_rst_reset_seq seq = clk_rst_reset_seq::type_id::create("seq");
    seq.hold_ns      = 200.0;
    seq.release_core = 1'b0;
    seq.start(env.clk_rst.sqr);
  endtask

  virtual task test_body();
    uvm_reg all[$];
    ral = env.ral;
    ral.default_map.get_registers(all);
    foreach (all[i]) void'($cast(regs[6'(all[i].get_offset() >> 2)], all[i]));
    repeat (4) @(posedge clk_vif.lite_aclk);

    check_all("in reset", 1'b1);
    release_resetn();
    wait_reset_done();
    check_all("after reset");
    rw_fields();
    other_registers();
    phy_reset_cmd();
    full_reset_cmd();
    reserved_offsets();
    unaligned();
    out_of_range();
    strobes();
    write_and_read();
    if (!cfg.phy_mode) lanes_not_built();
    check_all("at the end");
    `uvm_info("CSR", $sformatf("%0d register values checked", n_checks), UVM_LOW)
  endtask

  // ------------------------------------------------------------------------------------------
  // Steps
  // ------------------------------------------------------------------------------------------

  local task release_resetn();
    clk_rst_op_seq seq = clk_rst_op_seq::type_id::create("seq");
    seq.target = CLK_RST_CORE;
    seq.op     = CLK_RST_RELEASE;
    seq.start(env.clk_rst.sqr);
  endtask

  local task rw_fields();
    foreach (regs[w]) begin
      logic [31:0] rw = rw_mask(regs[w]);
      if (rw == '0) continue;
      write_check(regs[w], '1);
      write_check(regs[w], '0);
      write_check(regs[w], 32'h5555_5555);
      write_check(regs[w], 32'hAAAA_AAAA);
      for (int b = 0; b < 32; b++)
        if (rw[b]) write_check(regs[w], 32'd1 << b);
      write_check(regs[w], regs[w].get_reset());
    end
  endtask

  // RO, RW1C and WO registers: nothing written may show up. BUFFER_RELEASE with every buffer
  // owned by hardware is ignored.
  local task other_registers();
    foreach (regs[w]) begin
      if (regs[w] == null || rw_mask(regs[w]) != '0) continue;
      write_check(regs[w], '1);
      write_check(regs[w], '0);
    end
  endtask

  local task phy_reset_cmd();
    logic [31:0] d;
    fork
      check_phy_rst_pulse("dphy_rst_req");
      begin
        wr(addr(ral.phy_config), 32'(ral.phy_config.get_reset()) | 32'h2);
        rd(addr(ral.core_status), d);
        if (d[0] !== 1'b1) err($sformatf("reset_in_progress %b during the PHY reset", d[0]));
      end
    join
    wait_reset_done();
    check_all("after dphy_rst_req");
  endtask

  // Every RW field is changed, then full_reset must bring the whole map back.
  local task full_reset_cmd();
    foreach (regs[w])
      if (regs[w] != null && rw_mask(regs[w]) != '0)
        write_check(regs[w], ~regs[w].get_reset());
    fork
      check_phy_rst_pulse("full_reset");
      wr(addr(ral.core_config), 32'h4);
    join
    wait_reset_done();
    check_all("after full_reset");
  endtask

  // The first reserved offset is written with no byte strobe, the others with random strobes.
  local task reserved_offsets();
    bit first = 1'b1;
    foreach (regs[w]) begin
      logic [31:0] d;
      if (regs[w] != null) continue;
      wr(12'(w * 4), '1, first ? 4'h0 : 4'($urandom_range(1, 15)));
      first = 1'b0;
      rd(12'(w * 4), d);
      expect_value(w, d, 32'h0, "reserved offset");
    end
    check_all("after the reserved offsets");
  endtask

  // Address bits [1:0] are not decoded: write and read back through other byte addresses.
  local task unaligned();
    foreach (regs[w]) begin
      if (regs[w] == null || rw_mask(regs[w]) == '0) continue;
      for (int b = 1; b < 4; b++) begin
        logic [31:0] d;
        wr(12'(w * 4 + b), safe(regs[w], $urandom()));
        rd(12'(w * 4 + (b + 1) % 4), d);
        expect_value(w, d, idle_value(regs[w]), "unaligned address");
      end
      write_check(regs[w], regs[w].get_reset());
    end
  endtask

  // 0x100 to 0xFFF: DECERR and no effect. Each write carries the complement of the register at
  // the same low address, which a decoder ignoring the upper bits would change.
  local task out_of_range();
    for (int a = 'h100; a < 'h1000; a += 4) begin
      int unsigned w = (a >> 2) & 63;
      logic [31:0] d, v;
      v = (regs[w] == null) ? $urandom() : safe(regs[w], ~idle_value(regs[w]));
      wr(12'(a + $urandom_range(3)), v, ($urandom_range(3) == 0) ? 4'($urandom()) : 4'hF);
      rd(12'(a), d);
    end
    check_all("after 0x100 to 0xFFF");
  endtask

  local task strobes();
    foreach (regs[w]) begin
      if (regs[w] == null || rw_mask(regs[w]) == '0) continue;
      for (int s = 0; s < 16; s++)
        write_check(regs[w], (s % 2) ? 32'h5A5A_A5A5 : 32'hA5A5_5A5A, 4'(s));
      write_check(regs[w], regs[w].get_reset());
    end
  endtask

  // A write and a read of the same register in one cycle: the write is served first, so the
  // read returns the new value.
  local task write_and_read();
    for (int n = 0; n < 16; n++) begin
      int unsigned w;
      do w = $urandom_range(63); while (regs[w] == null || rw_mask(regs[w]) == '0);
      begin
        axil_access_seq seq = axil_access_seq::type_id::create("seq");
        logic [31:0]    v   = safe(regs[w], ~idle_value(regs[w]));
        seq.kind    = AXIL_WRITE_READ;
        seq.addr    = 12'(w * 4);
        seq.rd_addr = 12'(w * 4);
        seq.data    = v;
        seq.b_delay = $urandom_range(2);
        seq.r_delay = $urandom_range(2);
        seq.start(env.axil.sqr);
        expect_value(w, seq.rd_data, idle_value(regs[w]), "read with a write in the same cycle");
        if (((seq.rd_data ^ v) & rw_mask(regs[w])) != '0)
          err($sformatf("%s: read 0x%08h with a write of 0x%08h in the same cycle",
                        regs[w].get_name(), seq.rd_data, v));
      end
    end
    foreach (regs[w])
      if (regs[w] != null && rw_mask(regs[w]) != '0) write_check(regs[w], regs[w].get_reset());
  endtask

  // PHY_CONFIG.dl_enable and forcerxmode keep the bits of lanes not built, which stay 0 on the
  // PHY side. The stop-state levels are set here directly; the PPI driver does not drive them
  // in this test.
  local task lanes_not_built();
    logic [3:0]  built = cfg.dut.lanes_built();
    logic [31:0] d;
    // phy_enable, cl_enable, dl_enable and forcerxmode all 1, then the same with phy_enable 0.
    write_check(ral.phy_config, 32'h7FD);
    repeat (4) @(posedge clk_vif.lite_aclk);
    if (ppi_vif.cl_enable !== 1'b1 || ppi_vif.dl_enable !== built ||
        ppi_vif.forcerxmode !== built)
      err($sformatf("PHY outputs cl_enable %b dl_enable %b forcerxmode %b, built lanes %b",
                    ppi_vif.cl_enable, ppi_vif.dl_enable, ppi_vif.forcerxmode, built));
    write_check(ral.phy_config, 32'h7F8);
    repeat (4) @(posedge clk_vif.lite_aclk);
    if (ppi_vif.cl_enable !== 1'b0 || ppi_vif.dl_enable !== 4'b0 ||
        ppi_vif.forcerxmode !== built)
      err($sformatf("phy_enable 0: cl_enable %b dl_enable %b forcerxmode %b",
                    ppi_vif.cl_enable, ppi_vif.dl_enable, ppi_vif.forcerxmode));
    write_check(ral.phy_config, ral.phy_config.get_reset());
    // In PHY mode ppi_glue drives stopstate, so this write is not compiled there.
`ifndef CSI2RX_PHY_MODE
    for (int s = 0; s < 6; s++) begin
      ppi_vif.stopstate = (s < 4) ? 4'(1 << s) : ((s == 4) ? 4'hF : 4'h0);
      repeat (2 * cfg.dut.sync_stages + 4) @(posedge clk_vif.lite_aclk);
      rd(addr(ral.lane_status), d);
      expect_value(addr(ral.lane_status) >> 2, d, idle_value(ral.lane_status), "stop states");
    end
`endif
  endtask

  // ------------------------------------------------------------------------------------------
  // Expected values
  // ------------------------------------------------------------------------------------------

  // Bits of the RW fields, without the ones this test keeps at 0.
  local function logic [31:0] rw_mask(csi2rx_reg rg);
    uvm_reg_field f[$];
    logic [31:0]  m = '0;
    if (rg == null) return '0;
    rg.get_fields(f);
    foreach (f[i])
      if (f[i].get_access() == "RW")
        m |= ((64'd1 << f[i].get_n_bits()) - 1) << f[i].get_lsb_pos();
    return m & ~keep_zero(rg);
  endfunction

  local function logic [31:0] keep_zero(csi2rx_reg rg);
    if (rg == ral.core_config) return 32'h4;   // full_reset
    if (rg == ral.phy_config)  return 32'h2;   // dphy_rst_req
    if (rg == ral.tpg_control) return 32'h1;   // tpg_enable
    return '0;
  endfunction

  // Value written to a register: the bits of keep_zero() at 0, and metadata_dt kept off 0x10,
  // 0x11, 0x2B and 0x2C while metadata_capture_en is 1, which would set the sticky dt_conflict.
  local function logic [31:0] safe(csi2rx_reg rg, logic [31:0] v);
    v &= ~keep_zero(rg);
    if (rg == ral.metadata_dt_config && v[8] && v[5:0] inside {6'h10, 6'h11, 6'h2B, 6'h2C})
      v[2] = ~v[2];
    return v;
  endfunction

  // Value of a register with no traffic: the model for the fields reg_sb predicts, the reset
  // value for the fields driven by hardware, and PHY_STATUS and the stop states of LANE_STATUS
  // from the PHY levels.
  local function logic [31:0] idle_value(csi2rx_reg rg);
    uvm_reg_field f[$];
    logic [31:0]  v     = '0;
    logic [3:0]   built = cfg.dut.lanes_built();
    rg.get_fields(f);
    foreach (f[i]) begin
      uvm_reg_data_t x = f[i].is_volatile() ? f[i].get_reset() : f[i].get_mirrored_value();
      v |= 32'(x << f[i].get_lsb_pos());
    end
    if (rg == ral.phy_status)
      v = {27'd0, ppi_vif.init_done, ~ppi_vif.cl_ulpsclknot, ppi_vif.cl_rxclkactivehs,
           ~ppi_vif.cl_ulpsactivenot, ppi_vif.cl_stopstate};
    if (rg == ral.lane_status)
      for (int x = 0; x < 4; x++)
        v[8 * x] = ppi_vif.stopstate[x] & built[x];
    return v;
  endfunction

  // Reads every offset 0x00 to 0xFC. In reset every register holds its reset value, with
  // reset_in_progress at 1.
  local task check_all(string what, bit in_reset = 1'b0);
    foreach (regs[w]) begin
      logic [31:0] d, exp;
      rd(12'(w * 4), d);
      if (regs[w] == null)  exp = '0;
      else if (in_reset)    exp = 32'(regs[w].get_reset());
      else                  exp = idle_value(regs[w]);
      if (in_reset && regs[w] == ral.core_status) exp[0] = 1'b1;
      expect_value(w, d, exp, what);
    end
  endtask

  local function logic [11:0] addr(uvm_reg rg);
    return 12'(rg.get_offset());
  endfunction

  local task write_check(csi2rx_reg rg, logic [31:0] v, logic [3:0] strb = 4'hF);
    logic [31:0] d;
    wr(addr(rg), safe(rg, v), strb);
    rd(addr(rg), d);
    expect_value(addr(rg) >> 2, d, idle_value(rg),
                 $sformatf("after a write of 0x%08h strobe %b", v, strb));
  endtask

  local function void expect_value(int unsigned w, logic [31:0] got, logic [31:0] exp,
                                   string what);
    n_checks++;
    if (got !== exp)
      err($sformatf("%s (0x%02h) %s: 0x%08h, expected 0x%08h",
                    (regs[w] == null) ? "reserved" : regs[w].get_name(), w * 4, what, got, exp));
  endfunction

  local task wait_reset_done();
    logic [31:0] d;
    int unsigned n = 0;
    do begin
      rd(addr(ral.core_status), d);
      n++;
    end while (d[0] !== 1'b0 && n < 1000);
    if (d[0] !== 1'b0) `uvm_fatal("CSR", "reset_in_progress still 1 after 1000 reads")
  endtask

  // ------------------------------------------------------------------------------------------
  // Accesses, with random delays and AWPROT/ARPROT
  // ------------------------------------------------------------------------------------------

  local task wr(logic [11:0] addr, logic [31:0] data, logic [3:0] strb = 4'hF);
    axil_access_seq seq = axil_access_seq::type_id::create("seq");
    seq.kind        = AXIL_WRITE;
    seq.addr        = addr;
    seq.data        = data;
    seq.strb        = strb;
    seq.prot        = 3'($urandom());
    seq.rand_delays = 1'b1;
    seq.start(env.axil.sqr);
  endtask

  local task rd(logic [11:0] addr, output logic [31:0] data);
    axil_access_seq seq = axil_access_seq::type_id::create("seq");
    seq.kind        = AXIL_READ;
    seq.addr        = addr;
    seq.prot        = 3'($urandom());
    seq.rand_delays = 1'b1;
    seq.start(env.axil.sqr);
    data = seq.data;
  endtask

  local function void err(string msg);
    `uvm_error("CSR", msg)
  endfunction

endclass
