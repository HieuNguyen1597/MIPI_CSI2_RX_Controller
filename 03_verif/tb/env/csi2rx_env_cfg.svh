// File        : csi2rx_env_cfg.svh
// Description : Configuration of the environment, built by the test. lanes is the number of data
//               lanes in use; phy_ctrl is used in PHY mode only.

class csi2rx_env_cfg extends uvm_object;

  `uvm_object_utils(csi2rx_env_cfg)

  bit            phy_mode;
  int unsigned   lanes = 1;
  csi2rx_dut_cfg dut;
  clk_rst_cfg    clk;
  axil_cfg       axil;
  phy_ctrl_cfg   phy_ctrl;
  csi2_tx_cfg    tx;
  axi4_cfg       mem;

  function new(string name = "csi2rx_env_cfg");
    super.new(name);
  endfunction

endclass
