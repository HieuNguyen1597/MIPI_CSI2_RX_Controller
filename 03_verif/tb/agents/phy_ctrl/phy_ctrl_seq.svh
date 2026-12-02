// File        : phy_ctrl_seq.svh
// Description : phy_ctrl sequences.
//               phy_ctrl_setup_seq  PHY setup before its first reset release, with the PHY in
//                                   shutdown: testclr pulse, each test register of cfg written
//                                   and read back, then shutdownz released.

class phy_ctrl_setup_seq extends uvm_sequence #(phy_ctrl_item);

  `uvm_object_utils(phy_ctrl_setup_seq)

  phy_ctrl_cfg cfg;

  function new(string name = "phy_ctrl_setup_seq");
    super.new(name);
  endfunction

  task body();
    if (cfg == null) `uvm_fatal("PHY_CTRL", "phy_ctrl_setup_seq: cfg not set")
    do_item(PHY_CTRL_SHUTDOWNZ, '0, 8'h00);
    do_item(PHY_CTRL_TESTCLR, '0, '0);
    #(200.0);
    foreach (cfg.reg_addr[i]) begin
      do_item(PHY_CTRL_WRITE, cfg.reg_addr[i], cfg.reg_data[i]);
      do_item(PHY_CTRL_READ, cfg.reg_addr[i], '0);
      if (req.rd_data !== cfg.reg_data[i])
        `uvm_error("PHY_CTRL", $sformatf("test register 0x%03h reads 0x%02h, written 0x%02h",
                                         cfg.reg_addr[i], req.rd_data, cfg.reg_data[i]))
    end
    #(200.0);
    do_item(PHY_CTRL_SHUTDOWNZ, '0, 8'h01);
    `uvm_info("PHY_CTRL", {"PHY set up, ", cfg.convert2string()}, UVM_LOW)
  endtask

  local task do_item(phy_ctrl_kind_e kind, logic [11:0] addr, logic [7:0] data);
    req = phy_ctrl_item::type_id::create("req");
    start_item(req);
    req.kind = kind;
    req.addr = addr;
    req.data = data;
    finish_item(req);
  endtask

endclass
