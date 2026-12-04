// File        : csi2_tx_agent.svh
// Description : csi2_tx agent. Takes "cfg" from the configuration database, and "vif" (pad
//               driver) or, with cfg.ppi_mode, "ppi_vif" (PPI driver); ap carries every burst
//               sent.

class csi2_tx_agent extends uvm_agent;

  `uvm_component_utils(csi2_tx_agent)

  uvm_sequencer #(csi2_tx_item)      sqr;
  csi2_tx_pad_driver                 drv;
  csi2_tx_ppi_driver                 ppi_drv;
  uvm_analysis_port #(csi2_tx_burst) ap;
  csi2_tx_cfg                        cfg;
  virtual phy_pad_if                 vif;
  virtual ppi_if                     ppi_vif;

  function new(string name, uvm_component parent);
    super.new(name, parent);
  endfunction

  function void build_phase(uvm_phase phase);
    super.build_phase(phase);
    if (!uvm_config_db #(csi2_tx_cfg)::get(this, "", "cfg", cfg))
      `uvm_fatal("NOCFG", "csi2_tx_cfg not set")
    sqr = uvm_sequencer #(csi2_tx_item)::type_id::create("sqr", this);
    if (cfg.ppi_mode) begin
      if (!uvm_config_db #(virtual ppi_if)::get(this, "", "ppi_vif", ppi_vif))
        `uvm_fatal("NOVIF", "ppi_if not set")
      ppi_drv = csi2_tx_ppi_driver::type_id::create("ppi_drv", this);
    end
    else begin
      if (!uvm_config_db #(virtual phy_pad_if)::get(this, "", "vif", vif))
        `uvm_fatal("NOVIF", "phy_pad_if not set")
      drv = csi2_tx_pad_driver::type_id::create("drv", this);
    end
  endfunction

  function void connect_phase(uvm_phase phase);
    if (cfg.ppi_mode) begin
      ppi_drv.seq_item_port.connect(sqr.seq_item_export);
      ap          = ppi_drv.ap;
      ppi_drv.vif = ppi_vif;
      ppi_drv.cfg = cfg;
    end
    else begin
      drv.seq_item_port.connect(sqr.seq_item_export);
      ap      = drv.ap;
      drv.vif = vif;
      drv.cfg = cfg;
    end
  endfunction

endclass
