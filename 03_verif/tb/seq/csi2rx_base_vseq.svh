// File        : csi2rx_base_vseq.svh
// Description : Base of the virtual sequences: register access through the register model, field
//               extraction and polling. Started on no sequencer; env is set by the caller.

class csi2rx_base_vseq extends uvm_sequence #(uvm_sequence_item);

  `uvm_object_utils(csi2rx_base_vseq)

  csi2rx_env       env;
  csi2rx_reg_block ral;

  function new(string name = "csi2rx_base_vseq");
    super.new(name);
  endfunction

  task pre_body();
    if (env == null) `uvm_fatal("VSEQ", {get_name(), ": env not set"})
    ral = env.ral;
  endtask

  protected task wr(uvm_reg rg, uvm_reg_data_t v);
    uvm_status_e st;
    rg.write(st, v, UVM_FRONTDOOR, null, this);
    if (st != UVM_IS_OK)
      `uvm_error("VSEQ", $sformatf("%s: write of 0x%08h failed", rg.get_name(), v))
  endtask

  protected task rd(uvm_reg rg, output uvm_reg_data_t v);
    uvm_status_e st;
    rg.read(st, v, UVM_FRONTDOOR, null, this);
    if (st != UVM_IS_OK) `uvm_error("VSEQ", $sformatf("%s: read failed", rg.get_name()))
  endtask

  // Writes a register with its desired value: the mirror with the fields changed by set().
  protected task update_reg(uvm_reg rg);
    wr(rg, rg.get());
  endtask

  protected function uvm_reg_data_t fld(uvm_reg_field f, uvm_reg_data_t v);
    return (v >> f.get_lsb_pos()) & ((64'd1 << f.get_n_bits()) - 1);
  endfunction

  // Reads the register of f every interval_ns until f equals exp or timeout_ns has passed.
  // v is the last value read.
  protected task poll(uvm_reg_field f, uvm_reg_data_t exp, realtime timeout_ns,
                      realtime interval_ns, output uvm_reg_data_t v, output bit ok);
    realtime t0 = $realtime;
    forever begin
      rd(f.get_parent(), v);
      ok = (fld(f, v) == exp);
      if (ok || $realtime - t0 >= timeout_ns) break;
      #(interval_ns);
    end
  endtask

endclass
