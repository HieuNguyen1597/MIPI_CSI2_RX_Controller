// File        : phy_ctrl_cfg.svh
// Description : Configuration of the phy_ctrl agent. The codes come from the PHY RTL: the
//               hsfreqrange decode table and the cfg_clk timebase.

class phy_ctrl_cfg extends uvm_object;

  `uvm_object_utils(phy_ctrl_cfg)

  int unsigned rate_mbps   = 1500;
  real         cfg_mhz     = 27.0;
  real         testclk_mhz = 10.0;
  real         testclr_ns  = 1000.0;

  // Test registers written before the PHY leaves shutdown. 0x009 = 0x11 sets noalign_error:
  // errsotsynchs_x then reports lane x only, as the DUT expects.
  logic [11:0] reg_addr [$];
  logic [7:0]  reg_data [$];

  function new(string name = "phy_ctrl_cfg");
    super.new(name);
    reg_addr.push_back(12'h009);
    reg_data.push_back(8'h11);
  endfunction

  // -1 for a rate with no code here.
  function int hsfreqrange();
    case (rate_mbps)
      500:     return 'h26;
      1000:    return 'h0A;
      1500:    return 'h2C;
      default: return -1;
    endcase
  endfunction

  function logic [7:0] cfgclkfreqrange();
    return 8'(int'((cfg_mhz - 17.0) * 4.0));
  endfunction

  function string convert2string();
    return $sformatf("%0d Mb/s: hsfreqrange 0x%02h, cfgclkfreqrange 0x%02h at %0.1f MHz",
                     rate_mbps, hsfreqrange(), cfgclkfreqrange(), cfg_mhz);
  endfunction

endclass
