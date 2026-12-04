// File        : clk_rst_cfg.svh
// Description : Clock frequencies of the clk_rst agent, set from a clock profile of the test plan.

class clk_rst_cfg extends uvm_object;

  `uvm_object_utils(clk_rst_cfg)

  string profile    = "NOM";
  real   sys_mhz    = 250.0;
  real   mm_mhz     = 200.0;
  real   lite_mhz   = 100.0;
  real   axis_mhz   = 550.0;
  real   cfg_mhz    = 27.0;
  bit    cfg_clk_on = 1'b0;   // PHY mode only

  function new(string name = "clk_rst_cfg");
    super.new(name);
  endfunction

  // NOM, MIN, LITE50 or LITE200; returns 0 for any other name. MIN also takes axis_aclk down to
  // 224 MHz.
  function bit set_profile(string name);
    profile  = name.toupper();
    sys_mhz  = 250.0;
    mm_mhz   = 200.0;
    lite_mhz = 100.0;
    axis_mhz = 550.0;
    case (profile)
      "NOM":     ;
      "MIN":     begin sys_mhz = 224.0; axis_mhz = 224.0; end
      "LITE50":  lite_mhz = 50.0;
      "LITE200": lite_mhz = 200.0;
      default:   return 1'b0;
    endcase
    return 1'b1;
  endfunction

  function string convert2string();
    return $sformatf({"%s: sys_clk %0.1f MHz, mm_aclk %0.1f MHz, lite_aclk %0.1f MHz, ",
                      "axis_aclk %0.1f MHz%s"}, profile, sys_mhz, mm_mhz, lite_mhz, axis_mhz,
                     cfg_clk_on ? $sformatf(", cfg_clk %0.1f MHz", cfg_mhz) : "");
  endfunction

endclass
