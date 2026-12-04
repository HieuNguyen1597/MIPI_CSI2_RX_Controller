// File        : csi2rx_reg_cov.svh
// Description : cg_reg, sampled once per AXI4-Lite transaction: word offset and direction, WSTRB,
//               implemented and reserved offsets and the range above 0xFF, and reads presented
//               while a write is in progress.

class csi2rx_reg_cov extends uvm_subscriber #(axil_item);

  `uvm_component_utils(csi2rx_reg_cov)

  typedef enum {AREA_REG, AREA_RESERVED, AREA_DECERR} area_e;

  csi2rx_reg_block ral;

  local logic [5:0] word;
  local bit         is_write;
  local logic [3:0] strb;
  local area_e      area;
  local bit         concurrent;

  covergroup cg_reg;
    option.per_instance = 1;
    cp_word:  coverpoint word iff (area != AREA_DECERR);
    cp_dir:   coverpoint is_write { bins read = {1'b0}; bins write = {1'b1}; }
    cp_area:  coverpoint area;
    cp_strb:  coverpoint strb iff (is_write);
    cp_concurrent: coverpoint concurrent iff (!is_write) { bins read_during_write = {1'b1}; }
    x_word_dir:  cross cp_word, cp_dir;
    x_area_dir:  cross cp_area, cp_dir;
    x_area_strb: cross cp_area, cp_strb;
  endgroup

  function new(string name, uvm_component parent);
    super.new(name, parent);
    cg_reg = new();
  endfunction

  function void write(axil_item t);
    word       = t.addr[7:2];
    is_write   = (t.kind == AXIL_WRITE);
    strb       = t.strb;
    concurrent = t.concurrent;
    if (t.addr >= 12'h100)
      area = AREA_DECERR;
    else if (ral.default_map.get_reg_by_offset({t.addr[11:2], 2'b00}) == null)
      area = AREA_RESERVED;
    else
      area = AREA_REG;
    cg_reg.sample();
  endfunction

endclass
