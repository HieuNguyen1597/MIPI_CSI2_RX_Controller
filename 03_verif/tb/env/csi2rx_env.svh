// File        : csi2rx_env.svh
// Description : System environment. Takes "cfg" from the configuration database and the virtual
//               interfaces set by the test. The register model is built for the parameters of the
//               DUT and accessed through the axil agent; reg_sb keeps it up to date from the
//               monitor. The csi2_tx agent drives the PHY pads in PHY mode, where the phy_ctrl
//               agent sets up the PHY, and the PPI in PPI mode; in both modes ppi_checker
//               compares the PPI with the bursts sent. The reference model predicts the image
//               lines from the same bursts, and stream_sb compares them with the lines the axis
//               agent receives. The control model predicts the events of the core from the bursts
//               and the register writes; irq_checker compares them with the interrupt flags,
//               counters and ERROR_CAPTURE inside the core, and with csi2_irq, and reg_sb compares
//               the status registers read with the values the core held. The DMA model follows
//               the captures of the control model and the DMA registers; the axi4 agent is the
//               memory written by the DMA, mem_sb compares its content with the DMA model, and
//               axi_checker checks the AXI4 protocol and the burst rules of the DMA.

class csi2rx_env extends uvm_env;

  `uvm_component_utils(csi2rx_env)

  csi2rx_env_cfg     cfg;
  clk_rst_agent      clk_rst;
  axil_agent         axil;
  phy_ctrl_agent     phy_ctrl;
  csi2_tx_agent      csi2_tx;
  csi2rx_reg_block   ral;
  axil_reg_adapter   adapter;
  csi2rx_reg_sb      reg_sb;
  csi2rx_reg_cov     reg_cov;
  ppi_monitor        ppi_mon;
  ppi_checker        ppi_chk;
  axis_agent         axis;
  csi2rx_ref_model   ref_model;
  csi2rx_stream_sb   stream_sb;
  csi2rx_ctrl_model  ctrl_model;
  csi2rx_irq_checker irq_chk;
  axi4_agent         axi4;
  csi2rx_dma_model   dma;
  csi2rx_mem_sb      mem_sb;
  csi2rx_axi_checker axi_chk;
  csi2rx_cov         cov;

  function new(string name, uvm_component parent);
    super.new(name, parent);
  endfunction

  function void build_phase(uvm_phase phase);
    super.build_phase(phase);
    if (!uvm_config_db #(csi2rx_env_cfg)::get(this, "", "cfg", cfg))
      `uvm_fatal("NOCFG", "csi2rx_env_cfg not set")
    uvm_config_db #(clk_rst_cfg)::set(this, "clk_rst", "cfg", cfg.clk);
    uvm_config_db #(axil_cfg)::set(this, "axil", "cfg", cfg.axil);
    clk_rst = clk_rst_agent::type_id::create("clk_rst", this);
    axil    = axil_agent::type_id::create("axil", this);
    if (cfg.phy_mode) begin
      uvm_config_db #(phy_ctrl_cfg)::set(this, "phy_ctrl", "cfg", cfg.phy_ctrl);
      phy_ctrl = phy_ctrl_agent::type_id::create("phy_ctrl", this);
    end
    uvm_config_db #(csi2_tx_cfg)::set(this, "csi2_tx", "cfg", cfg.tx);
    csi2_tx = csi2_tx_agent::type_id::create("csi2_tx", this);
    ppi_mon = ppi_monitor::type_id::create("ppi_mon", this);
    ppi_chk = ppi_checker::type_id::create("ppi_checker", this);
    axis      = axis_agent::type_id::create("axis", this);
    ref_model = csi2rx_ref_model::type_id::create("ref_model", this);
    stream_sb = csi2rx_stream_sb::type_id::create("stream_sb", this);
    ctrl_model = csi2rx_ctrl_model::type_id::create("ctrl_model", this);
    irq_chk    = csi2rx_irq_checker::type_id::create("irq_checker", this);
    axi4       = axi4_agent::type_id::create("axi4", this);
    dma        = csi2rx_dma_model::type_id::create("dma_model", this);
    mem_sb     = csi2rx_mem_sb::type_id::create("mem_sb", this);
    axi_chk    = csi2rx_axi_checker::type_id::create("axi_checker", this);
    reg_sb  = csi2rx_reg_sb::type_id::create("reg_sb", this);
    reg_cov = csi2rx_reg_cov::type_id::create("reg_cov", this);
    cov     = csi2rx_cov::type_id::create("cov", this);
    adapter = axil_reg_adapter::type_id::create("adapter");
    ral     = csi2rx_reg_block::type_id::create("ral");
    ral.build_model(cfg.dut.max_lanes, cfg.dut.n_extract, cfg.dut.max_outstanding);
    ral.lock_model();
    ral.reset();
  endfunction

  function void connect_phase(uvm_phase phase);
    if (!uvm_config_db #(virtual clk_rst_if)::get(this, "clk_rst", "vif", reg_sb.crst))
      `uvm_fatal("NOVIF", "clk_rst_if not set")
    reg_sb.ral  = ral;
    reg_cov.ral = ral;
    axil.mon.ap.connect(reg_sb.analysis_export);
    axil.mon.ap.connect(reg_cov.analysis_export);
    if (cfg.axil.is_active) ral.default_map.set_sequencer(axil.sqr, adapter);
    ral.default_map.set_auto_predict(0);
    if (!uvm_config_db #(virtual ppi_if)::get(this, "", "ppi_vif", ppi_mon.vif))
      `uvm_fatal("NOVIF", "ppi_if not set")
    ppi_chk.vif     = ppi_mon.vif;
    ppi_chk.clk_vif = reg_sb.crst;
    ppi_chk.lanes   = cfg.lanes;
    csi2_tx.ap.connect(ppi_chk.tx_export);
    ppi_mon.ap.connect(ppi_chk.ppi_export);
    ref_model.ral = ral;
    csi2_tx.ap.connect(ref_model.analysis_export);
    ref_model.line_ap.connect(stream_sb.exp_export);
    ref_model.abort_ap.connect(stream_sb.abort_export);
    axil.mon.ap.connect(ref_model.axil_export);
    axis.line_ap.connect(stream_sb.obs_export);
    stream_sb.sink = axis.sink;
    connect_ctrl();
  endfunction

  // Coverage of each covergroup in this run; the coverage of a regression is the merged
  // database of the simulator.
  function void report_phase(uvm_phase phase);
    real   c [string];
    string s = "";
    c["cg_link"]     = cov.cg_link.get_coverage();
    c["cg_lane"]     = cov.cg_lane.get_coverage();
    c["cg_pkt"]      = cov.cg_pkt.get_coverage();
    c["cg_geom"]     = ref_model.cg_geom.get_coverage();
    c["cg_out"]      = stream_sb.cg_out.get_coverage();
    c["cg_capture"]  = cov.cg_capture.get_coverage();
    c["cg_drop"]     = ctrl_model.cg_drop.get_coverage();
    c["cg_dma"]      = dma.cg_dma.get_coverage();
    c["cg_irq_flag"] = irq_chk.cg_irq_flag.get_coverage();
    c["cg_irq_misc"] = irq_chk.cg_irq_misc.get_coverage();
    c["cg_reg"]      = reg_cov.cg_reg.get_coverage();
    c["cg_reset"]    = cov.cg_reset.get_coverage();
    c["cg_clk"]      = cov.cg_clk.get_coverage();
    c["cg_src"]      = cov.cg_src.get_coverage();
    foreach (c[k]) s = {s, $sformatf(" %s %0.1f", k, c[k])};
    `uvm_info("COV", {"coverage of this run (%):", s}, UVM_LOW)
  endfunction

  local function void connect_ctrl();
    realtime sys_ns = 1000.0 / cfg.clk.sys_mhz;
    virtual csi2rx_tap_if tap;
    if (!uvm_config_db #(virtual csi2rx_tap_if)::get(this, "", "tap_vif", tap))
      `uvm_fatal("NOVIF", "csi2rx_tap_if not set")
    if (!uvm_config_db #(virtual irq_if)::get(this, "", "irq_vif", irq_chk.irq))
      `uvm_fatal("NOVIF", "irq_if not set")
    ctrl_model.ral     = ral;
    ctrl_model.dut     = cfg.dut;
    ctrl_model.crst    = reg_sb.crst;
    ctrl_model.tap     = tap;
    ref_model.tap      = tap;
    ctrl_model.lanes   = cfg.lanes;
    ctrl_model.tail_ns = cfg.dut.rst_tail * sys_ns;
    csi2_tx.ap.connect(ctrl_model.analysis_export);
    axil.mon.ap.connect(ctrl_model.axil_export);
    ctrl_model.abort_ap.connect(stream_sb.abort_export);
    ctrl_model.abort_ap.connect(ref_model.cut_export);
    ctrl_model.skip_ap.connect(ref_model.cut_export);
    irq_chk.tap    = tap;
    irq_chk.ppi    = ppi_mon.vif;
    irq_chk.crst   = reg_sb.crst;
    irq_chk.dut    = cfg.dut;
    irq_chk.model  = ctrl_model;
    irq_chk.ral    = ral;
    irq_chk.sys_ns = sys_ns;
    ctrl_model.evt_ap.connect(irq_chk.evt_export);
    axil.mon.ap.connect(irq_chk.axil_export);
    reg_sb.chk   = irq_chk;
    reg_sb.model = ctrl_model;
    connect_dma(tap);
  endfunction

  local function void connect_dma(virtual csi2rx_tap_if tap);
    ctrl_model.dma = dma;
    dma.ral        = ral;
    dma.dut        = cfg.dut;
    dma.tap        = tap;
    dma.mem_sb     = mem_sb;
    dma.ts_scale   = real'(cfg.dut.ts_incr) / 2.0 ** 24 * cfg.clk.sys_mhz / 1000.0;
    axil.mon.ap.connect(dma.axil_export);
    dma.evt_ap.connect(irq_chk.evt_export);
    mem_sb.dma = dma;
    mem_sb.mem = axi4.mem;
    mem_sb.tap = tap;
    axi4.ap.connect(mem_sb.analysis_export);
    axi_chk.vif    = axi4.vif;
    axi_chk.dut    = cfg.dut;
    axi_chk.dma    = dma;
    axi_chk.cyc_ns = 1000.0 / ((cfg.dut.async_mm_clk != 0) ? cfg.clk.mm_mhz : cfg.clk.sys_mhz);
    axi4.ap.connect(axi_chk.analysis_export);
    // Coverage: its imps are called before those of reg_sb, so the register model still holds
    // the values before each write.
    cov.cfg  = cfg;
    cov.ral  = ral;
    cov.ctrl = ctrl_model;
    cov.tap  = tap;
    cov.crst = reg_sb.crst;
    csi2_tx.ap.connect(cov.tx_export);
    axil.mon.ap.connect(cov.axil_export);
    ctrl_model.evt_ap.connect(cov.evt_export);
  endfunction

endclass
