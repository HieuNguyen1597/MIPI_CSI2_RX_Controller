// File        : axi4_cfg.svh
// Description : Settings of the axi4 slave. Each wait is drawn per transfer between its min and
//               max, in aclk cycles:
//               - aw_wait: AWREADY low after an address before the next one is taken;
//               - w_wait: WREADY low before each data beat;
//               - b_wait: from the last data beat of a burst, once its address has been taken,
//                 to BVALID.
//               stall(): AWREADY and WREADY low from now for the given time, as a busy
//               interconnect would hold them. Response rules: the next count bursts whose start
//               address lies in [lo, hi] are answered with resp; the bursts not matched get OKAY.
//               The bytes of a burst answered with an error are still written.

class axi4_cfg extends uvm_object;

  `uvm_object_utils(axi4_cfg)

  typedef struct {
    longint unsigned lo;
    longint unsigned hi;
    logic [1:0]      resp;
    int unsigned     count;
  } resp_rule_t;

  int unsigned aw_wait_min = 0;
  int unsigned aw_wait_max = 2;
  int unsigned w_wait_min  = 0;
  int unsigned w_wait_max  = 1;
  int unsigned b_wait_min  = 2;
  int unsigned b_wait_max  = 12;
  realtime     stall_until;
  resp_rule_t  rules [$];

  function new(string name = "axi4_cfg");
    super.new(name);
  endfunction

  function void stall(realtime ns);
    if ($realtime + ns > stall_until) stall_until = $realtime + ns;
  endfunction

  function bit stalled();
    return $realtime < stall_until;
  endfunction

  function void add_rule(longint unsigned lo, longint unsigned hi, logic [1:0] resp,
                         int unsigned count = 1);
    resp_rule_t r;
    r.lo    = lo;
    r.hi    = hi;
    r.resp  = resp;
    r.count = count;
    rules.push_back(r);
  endfunction

  function void clear_rules();
    rules.delete();
  endfunction

  // Response of a burst starting at addr; a rule used up is removed.
  function logic [1:0] resp_for(longint unsigned addr);
    foreach (rules[i])
      if (addr >= rules[i].lo && addr <= rules[i].hi) begin
        logic [1:0] r = rules[i].resp;
        if (--rules[i].count == 0) rules.delete(i);
        return r;
      end
    return AXI4_OKAY;
  endfunction

  function int unsigned pick(int unsigned lo, int unsigned hi);
    return (hi > lo) ? $urandom_range(hi, lo) : lo;
  endfunction

  function string convert2string();
    return $sformatf("AXI4 memory waits: AW %0d-%0d, W %0d-%0d, B %0d-%0d cycles",
                     aw_wait_min, aw_wait_max, w_wait_min, w_wait_max, b_wait_min, b_wait_max);
  endfunction

endclass
