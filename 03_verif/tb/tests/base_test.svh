// File        : base_test.svh
// Description : Base of all tests: builds the configuration and the environment, starts the clocks
//               and applies the power-on reset, then runs test_body(). In PHY mode the PHY is set
//               up first, while resetn is still low. It also checks phy_core_rst around the
//               reset: high while resetn is low, then released no earlier than PHY_RST_CYCLES
//               lite_aclk cycles after resetn. Run on its own, the test ends once that check is
//               done. After test_body() it waits until stream_sb has received every line it
//               expects. Before the run, the ECC and CRC of csi2_tx are checked against the
//               examples of the CSI-2 specification, and the pixel unpacking of the reference
//               model against the cases of MAS 6.6.
//               Plusargs: +CLK_PROFILE=NOM|MIN|LITE50|LITE200 (default NOM), +LANES lanes used, at
//               most MAX_LANES (default MAX_LANES), +RATE line rate in Mb/s (default 1500): 500,
//               1000 or 1500 in PHY mode, 80 to 1792 in PPI mode with rxbyteclkhs no faster than
//               sys_clk; PPI mode only: +STOP_NS time from the PHY reset to Stop State (default
//               10000).

class base_test extends uvm_test;

  `uvm_component_utils(base_test)

  csi2rx_env_cfg        cfg;
  csi2rx_env            env;
  virtual ppi_if        ppi_vif;
  virtual clk_rst_if    clk_vif;
  virtual axil_if       axil_vif;
  virtual irq_if        irq_vif;
  virtual axis_if       axis_vif;
  virtual phy_pad_if    pad_vif;
  virtual phy_ctrl_if   phy_ctrl_vif;
  virtual csi2rx_tap_if tap_vif;
  axi4_vif_t            axi4_vif;
  int unsigned          lanes;
  bit                   rst_checked;
  // Last phy_core_rst pulse: high time in lite_aclk cycles, and the time it fell.
  int unsigned          phy_rst_cycles;
  realtime              phy_rst_fall_t;
  // Self-check: corrupt the known answers of csi2_pkt, or expect a longer phy_core_rst.
  bit                   fault_known;
  bit                   fault_rst;

  function new(string name, uvm_component parent);
    super.new(name, parent);
  endfunction

  function void build_phase(uvm_phase phase);
    string       profile = "NOM";
    int unsigned rate    = 1500;
    super.build_phase(phase);
    test_name = get_type_name();
    cfg = csi2rx_env_cfg::type_id::create("cfg");
    if (!uvm_config_db #(csi2rx_dut_cfg)::get(this, "", "dut_cfg", cfg.dut))
      `uvm_fatal("NOCFG", "dut_cfg not set by tb_top")
    if (!uvm_config_db #(bit)::get(this, "", "phy_mode", cfg.phy_mode))
      `uvm_fatal("NOCFG", "phy_mode not set by tb_top")
    if (!uvm_config_db #(virtual ppi_if)::get(this, "", "ppi_vif", ppi_vif))
      `uvm_fatal("NOVIF", "ppi_if not set")
    if (!uvm_config_db #(virtual clk_rst_if)::get(this, "", "clk_rst_vif", clk_vif))
      `uvm_fatal("NOVIF", "clk_rst_if not set")
    if (!uvm_config_db #(virtual axil_if)::get(this, "", "axil_vif", axil_vif))
      `uvm_fatal("NOVIF", "axil_if not set")
    if (!uvm_config_db #(virtual irq_if)::get(this, "", "irq_vif", irq_vif))
      `uvm_fatal("NOVIF", "irq_if not set")
    if (!uvm_config_db #(virtual axis_if)::get(this, "", "axis_vif", axis_vif))
      `uvm_fatal("NOVIF", "axis_if not set")
    cfg.clk = clk_rst_cfg::type_id::create("clk");
    void'($value$plusargs("CLK_PROFILE=%s", profile));
    if (!cfg.clk.set_profile(profile))
      `uvm_fatal("CFG", $sformatf("unknown clock profile %s", profile))
    void'($value$plusargs("AXIS_MHZ=%f", cfg.clk.axis_mhz));
    cfg.clk.cfg_clk_on = cfg.phy_mode;
    cfg.axil = axil_cfg::type_id::create("axil");
    lanes = cfg.dut.max_lanes;
    void'($value$plusargs("LANES=%d", lanes));
    if (!(lanes inside {1, 2, 4}) || lanes > cfg.dut.max_lanes)
      `uvm_fatal("CFG", $sformatf("LANES=%0d with MAX_LANES=%0d", lanes, cfg.dut.max_lanes))
    void'($value$plusargs("RATE=%d", rate));
    if (cfg.phy_mode ? !(rate inside {500, 1000, 1500})
                     : (rate < 80 || rate > 1792 || rate / 8.0 > cfg.clk.sys_mhz))
      `uvm_fatal("CFG", $sformatf("RATE=%0d in %s mode with sys_clk %0.1f MHz", rate,
                                  cfg.phy_mode ? "PHY" : "PPI", cfg.clk.sys_mhz))
    cfg.lanes        = lanes;
    cfg.tx           = csi2_tx_cfg::type_id::create("tx");
    cfg.tx.rate_mbps = rate;
    cfg.tx.lanes     = lanes;
    cfg.tx.ppi_mode  = !cfg.phy_mode;
    void'($value$plusargs("STOP_NS=%f", cfg.tx.stop_state_ns));
    uvm_config_db #(csi2rx_env_cfg)::set(this, "env", "cfg", cfg);
    uvm_config_db #(virtual clk_rst_if)::set(this, "env.clk_rst", "vif", clk_vif);
    uvm_config_db #(virtual axil_if)::set(this, "env.axil", "vif", axil_vif);
    uvm_config_db #(virtual axis_if)::set(this, "env.axis", "vif", axis_vif);
    if (!uvm_config_db #(axi4_vif_t)::get(this, "", "axi4_vif", axi4_vif))
      `uvm_fatal("NOVIF", "axi4_if not set")
    cfg.mem = axi4_cfg::type_id::create("mem");
    uvm_config_db #(axi4_vif_t)::set(this, "env.axi4", "vif", axi4_vif);
    uvm_config_db #(axi4_cfg)::set(this, "env.axi4", "cfg", cfg.mem);
    if (cfg.phy_mode) begin
      if (!uvm_config_db #(virtual phy_pad_if)::get(this, "", "pad_vif", pad_vif))
        `uvm_fatal("NOVIF", "phy_pad_if not set")
      if (!uvm_config_db #(virtual phy_ctrl_if)::get(this, "", "phy_ctrl_vif", phy_ctrl_vif))
        `uvm_fatal("NOVIF", "phy_ctrl_if not set")
      cfg.phy_ctrl           = phy_ctrl_cfg::type_id::create("phy_ctrl");
      cfg.phy_ctrl.rate_mbps = rate;
      cfg.phy_ctrl.cfg_mhz   = cfg.clk.cfg_mhz;
      uvm_config_db #(virtual phy_ctrl_if)::set(this, "env.phy_ctrl", "vif", phy_ctrl_vif);
      uvm_config_db #(virtual clk_rst_if)::set(this, "env.phy_ctrl", "clk_vif", clk_vif);
      uvm_config_db #(virtual phy_pad_if)::set(this, "env.csi2_tx", "vif", pad_vif);
    end
    else
      uvm_config_db #(virtual ppi_if)::set(this, "env.csi2_tx", "ppi_vif", ppi_vif);
    uvm_config_db #(virtual ppi_if)::set(this, "env", "ppi_vif", ppi_vif);
    uvm_config_db #(virtual irq_if)::set(this, "env", "irq_vif", irq_vif);
    if (!uvm_config_db #(virtual csi2rx_tap_if)::get(this, "", "tap_vif", tap_vif))
      `uvm_fatal("NOVIF", "csi2rx_tap_if not set")
    uvm_config_db #(virtual csi2rx_tap_if)::set(this, "env", "tap_vif", tap_vif);
    env = csi2rx_env::type_id::create("env", this);
  endfunction

  function void end_of_elaboration_phase(uvm_phase phase);
    `uvm_info("CFG", $sformatf("%s mode, %0d lane(s), %s", cfg.phy_mode ? "PHY" : "PPI", lanes,
                               cfg.clk.convert2string()), UVM_LOW)
    if (cfg.phy_mode) `uvm_info("CFG", cfg.phy_ctrl.convert2string(), UVM_LOW)
    `uvm_info("CFG", cfg.tx.convert2string(), UVM_LOW)
    `uvm_info("CFG", cfg.dut.convert2string(), UVM_LOW)
  endfunction

  function void start_of_simulation_phase(uvm_phase phase);
    void'(csi2_known_answers(fault_known));
    void'(csi2rx_pix_known_answers());
  endfunction

  task run_phase(uvm_phase phase);
    phase.raise_objection(this);
    fork
      check_phy_core_rst();
    join_none
    if (cfg.phy_mode) phy_setup();
    power_on_reset();
    test_body();
    env.stream_sb.wait_drained();
    phase.drop_objection(this);
  endtask

  virtual task test_body();
    wait (rst_checked);
    #(1000.0);
  endtask

  // resetn and lite_aresetn are low from time 0.
  local task phy_setup();
    phy_ctrl_setup_seq seq = phy_ctrl_setup_seq::type_id::create("seq");
    seq.cfg = cfg.phy_ctrl;
    seq.start(env.phy_ctrl.sqr);
  endtask

  virtual task power_on_reset();
    clk_rst_reset_seq seq = clk_rst_reset_seq::type_id::create("seq");
    seq.hold_ns = 200.0;
    seq.start(env.clk_rst.sqr);
  endtask

  local task check_phy_core_rst();
    int unsigned cycles = 0;
    int unsigned limit  = 2 * cfg.dut.phy_rst_cycles + 16;
    int unsigned min    = fault_rst ? limit : cfg.dut.phy_rst_cycles;
    // Sampled at the second edge: without an X to 0 change at time 0, the flop is set at the first.
    repeat (2) @(posedge clk_vif.lite_aclk);
    if (clk_vif.resetn !== 1'b0 || ppi_vif.phy_core_rst !== 1'b1)
      `uvm_error("RST", $sformatf("phy_core_rst is %b with resetn %b", ppi_vif.phy_core_rst,
                                  clk_vif.resetn))
    @(posedge clk_vif.resetn);
    while (ppi_vif.phy_core_rst === 1'b1 && cycles < limit) begin
      @(posedge clk_vif.lite_aclk);
      cycles++;
    end
    phy_rst_fall_t = $realtime;
    if (ppi_vif.phy_core_rst !== 1'b0)
      `uvm_error("RST", $sformatf("phy_core_rst is %b %0d lite_aclk cycles after resetn",
                                  ppi_vif.phy_core_rst, cycles))
    else if (cycles < min)
      `uvm_error("RST", $sformatf("phy_core_rst released after %0d lite_aclk cycles, below %0d",
                                  cycles, min))
    else
      `uvm_info("RST", $sformatf("phy_core_rst released %0d lite_aclk cycles after resetn", cycles),
                UVM_LOW)
    rst_checked = 1'b1;
  endtask

  // Pulse caused by a register write started together with this task: phy_core_rst is low at the
  // start, rises within 64 lite_aclk cycles and stays high at least PHY_RST_CYCLES cycles. The
  // level is sampled on lite_aclk.
  protected task check_phy_rst_pulse(string cause);
    int unsigned rise = 0;
    int unsigned n    = 0;
    phy_rst_cycles = 0;
    if (ppi_vif.phy_core_rst !== 1'b0) begin
      `uvm_error("RST", $sformatf("%s: phy_core_rst is %b before the command", cause,
                                  ppi_vif.phy_core_rst))
      return;
    end
    while (ppi_vif.phy_core_rst !== 1'b1 && rise < 64) begin
      @(posedge clk_vif.lite_aclk);
      rise++;
    end
    if (ppi_vif.phy_core_rst !== 1'b1) begin
      `uvm_error("RST", $sformatf("%s: phy_core_rst is %b %0d lite_aclk cycles after the command",
                                  cause, ppi_vif.phy_core_rst, rise))
      return;
    end
    while (ppi_vif.phy_core_rst === 1'b1 && n < 4 * cfg.dut.phy_rst_cycles) begin
      @(posedge clk_vif.lite_aclk);
      n++;
    end
    phy_rst_cycles = n;
    phy_rst_fall_t = $realtime;
    if (ppi_vif.phy_core_rst !== 1'b0)
      `uvm_error("RST", $sformatf("%s: phy_core_rst is %b after %0d lite_aclk cycles", cause,
                                  ppi_vif.phy_core_rst, n))
    else if (n < cfg.dut.phy_rst_cycles)
      `uvm_error("RST", $sformatf("%s: phy_core_rst high for %0d lite_aclk cycles, below %0d",
                                  cause, n, cfg.dut.phy_rst_cycles))
    else
      `uvm_info("RST", $sformatf("%s: phy_core_rst rose after %0d lite_aclk cycles, high %0d",
                                 cause, rise, n), UVM_LOW)
  endtask

endclass
