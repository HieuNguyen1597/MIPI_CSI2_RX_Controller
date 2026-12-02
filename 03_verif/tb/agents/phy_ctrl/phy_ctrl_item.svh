// File        : phy_ctrl_item.svh
// Description : One PHY control action: testclr pulse, test register write or read, or a new
//               shutdownz level (data[0]).

class phy_ctrl_item extends uvm_sequence_item;

  `uvm_object_utils(phy_ctrl_item)

  phy_ctrl_kind_e kind = PHY_CTRL_TESTCLR;
  logic [11:0]    addr;
  logic [7:0]     data;
  logic [7:0]     rd_data;

  function new(string name = "phy_ctrl_item");
    super.new(name);
  endfunction

  function string convert2string();
    case (kind)
      PHY_CTRL_TESTCLR:   return "testclr pulse";
      PHY_CTRL_WRITE:     return $sformatf("test register 0x%03h <= 0x%02h", addr, data);
      PHY_CTRL_READ:      return $sformatf("test register 0x%03h = 0x%02h", addr, rd_data);
      default:            return $sformatf("shutdownz %b", data[0]);
    endcase
  endfunction

endclass
