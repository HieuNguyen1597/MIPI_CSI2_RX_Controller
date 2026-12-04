// File        : csi2rx_mem_sb.svh
// Description : mem_sb: the memory written by the DMA against csi2rx_dma_model.
//               - Each burst: the buffer it writes is HW_OWNED at its response; every byte with a
//                 strobe set lies in the buffer of its AWID bit 0, in the RAW region for AWID
//                 bit 1 = 0 and in a metadata area for 1, and is a byte expected in the capture
//                 that buffer holds, with its value. Offsets 0x28 to 0x7F of a metadata area,
//                 the padding of a line and a region with no data are never expected, so a
//                 write there is an error. The bytes are compared check_ns after the response,
//                 since the model takes a line or a record when its burst has ended on the
//                 link, which may be later than the core writes the first bytes of it. A burst
//                 into a line the model does not hold yet, while its capture is being written,
//                 is compared again every microsecond for up to line_wait_ns; so is one into a
//                 capture aborted by a write error, whose later lines may still be written.
//               - Release of a buffer as SW_OWNED_VALID: every expected byte has been written
//                 since the claim, and the timestamp of each record lies in the window of its
//                 lead Frame Start.
//               - Release as SW_OWNED_ERROR: the lines up to bufN_last_valid_line of every
//                 channel that joined the capture have been written; 0xFFFF reads as none.

class csi2rx_mem_sb extends uvm_subscriber #(axi4_burst);

  `uvm_component_utils(csi2rx_mem_sb)

  csi2rx_dma_model      dma;
  axi4_mem              mem;
  virtual csi2rx_tap_if tap;
  realtime              check_ns     = 3000.0;
  realtime              line_wait_ns = 200_000.0;

  typedef struct {
    realtime       due;
    realtime       t0;
    axi4_burst     b;
    csi2rx_dma_cap c;
    logic [15:0]   lvl;
    bit            valid;
  } job_t;

  local job_t        job_q [$];
  local event        job_added;
  local int unsigned n_bursts, n_bytes, n_valid, n_error, n_err;

  function new(string name, uvm_component parent);
    super.new(name, parent);
  endfunction

  function void write(axi4_burst t);
    job_t j;
    logic [1:0] own = t.id[0] ? tap.buf1_state : tap.buf0_state;
    if (own !== 2'b00)
      fail($sformatf("%s: response while buffer %0d is owned by software (%b)",
                     t.convert2string(), t.id[0], own));
    j.due = $realtime + check_ns;
    j.t0  = $realtime;
    j.b   = t;
    j.c   = dma.cap[t.id[0]];
    job_q.push_back(j);
    -> job_added;
  endfunction

  // Called by the DMA model when the core releases the buffer of c to software.
  function void final_check(csi2rx_dma_cap c, logic [15:0] lvl, bit valid);
    job_t j;
    if (c == null) return;
    j.due   = $realtime + check_ns + 100.0;
    j.c     = c;
    j.lvl   = lvl;
    j.valid = valid;
    job_q.push_back(j);
    -> job_added;
  endfunction

  // A job due within 1 ps is taken now: a shorter delay rounds to zero at the time precision
  // and would leave the loop in the same time step.
  task run_phase(uvm_phase phase);
    forever begin
      realtime t_next;
      if (job_q.size() == 0) @(job_added);
      t_next = job_q[0].due;
      foreach (job_q[i]) if (job_q[i].due < t_next) t_next = job_q[i].due;
      if (t_next > $realtime + 0.001) #(t_next - $realtime);
      for (int i = 0; i < job_q.size(); ) begin
        if (job_q[i].due > $realtime + 0.001) i++;
        else begin
          job_t j = job_q[i];
          job_q.delete(i);
          if (j.b != null && line_pending(j)) begin
            j.due = $realtime + 1000.0;
            job_q.push_back(j);
          end
          else if (j.b != null) check_burst(j.b, j.c);
          else if (j.valid) check_valid(j.c);
          else check_error(j.c, j.lvl);
        end
      end
    end
  endtask

  // A byte of the burst in the RAW region of its capture lies past the lines the model holds,
  // and the capture is still being written, so its line may not have ended on the link yet.
  local function bit line_pending(job_t j);
    csi2rx_dma_cap c = j.c;
    if (c == null || c.ended || $realtime - j.t0 >= line_wait_ns) return 1'b0;
    if (dma.cap[c.b] != c || (dma.st[c.b] != DMA_ST_WRITE && !dma.in_tail(c))) return 1'b0;
    for (int unsigned i = 0; i < j.b.beats(); i++) begin
      longint unsigned base = j.b.beat_addr(i) / AXI4_STRB_W * AXI4_STRB_W;
      for (int k = 0; k < AXI4_STRB_W; k++) begin
        int unsigned     off;
        longint unsigned a = base + k;
        if (j.b.strb[i][k] === 1'b1 && a >= c.base && a < c.base + 2 * c.size &&
            c.line_at(a, off) == null)
          return 1'b1;
      end
    end
    return 1'b0;
  endfunction

  // c is the capture the buffer of the burst held at its response.
  local function void check_burst(axi4_burst t, csi2rx_dma_cap c);
    n_bursts++;
    for (int unsigned i = 0; i < t.beats(); i++) begin
      longint unsigned base = t.beat_addr(i) / AXI4_STRB_W * AXI4_STRB_W;
      for (int k = 0; k < AXI4_STRB_W; k++)
        if (t.strb[i][k] === 1'b1) check_byte(t, c, base + k, t.data[i][8 * k +: 8]);
    end
  endfunction

  local function void check_byte(axi4_burst t, csi2rx_dma_cap c, longint unsigned a,
                                 logic [7:0] d);
    bit raw;
    n_bytes++;
    if (c == null || !c.holds(a)) begin
      fail($sformatf("%s: byte at 0x%08h outside buffer %0d", t.convert2string(), a, t.id[0]));
      return;
    end
    raw = (a < c.base + 2 * c.size);
    if (raw == t.id[1])
      fail($sformatf("%s: byte at 0x%08h in the %s of %s", t.convert2string(), a,
                     raw ? "RAW region" : "metadata area", c.name()));
    if (raw) begin
      int unsigned    off;
      csi2rx_dma_line l = c.line_at(a, off);
      if (l == null)
        fail($sformatf("%s: byte at 0x%08h outside the lines of %s", t.convert2string(), a,
                       c.name()));
      else begin
        l.w[off] = 1'b1;
        if (d !== l.d[off])
          fail($sformatf("%s: byte at 0x%08h is 0x%02h, expected 0x%02h in %s",
                         t.convert2string(), a, d, l.d[off], c.name()));
      end
      return;
    end
    c.written[a] = 1'b1;
    if (!c.kind.exists(a)) begin
      fail($sformatf("%s: byte at 0x%08h not expected in %s", t.convert2string(), a, c.name()));
      return;
    end
    if (c.kind[a] == 0 && d !== c.exp[a])
      fail($sformatf("%s: byte at 0x%08h is 0x%02h, expected 0x%02h in %s", t.convert2string(),
                     a, d, c.exp[a], c.name()));
  endfunction

  local function void check_valid(csi2rx_dma_cap c);
    int unsigned n_miss = 0;
    n_valid++;
    foreach (c.kind[a])
      if (c.kind[a] < 2 && !c.written.exists(a)) begin
        if (n_miss++ < 4)
          fail($sformatf("%s released valid, byte at 0x%08h not written", c.name(), a));
      end
    for (int x = 0; x < 2; x++)
      for (int i = 0; i < c.raw[x].size(); i++)
        if (!c.raw[x][i].complete() && n_miss++ < 4)
          fail($sformatf("%s released valid, line %0d of channel %0d not written", c.name(),
                         i, x));
    if (n_miss > 4)
      fail($sformatf("%s released valid, %0d bytes or lines not written", c.name(), n_miss));
    for (int x = 0; x < 2; x++)
      if (c.joined[x] && c.ts_known) begin
        logic [63:0] ts = {dma_word(c.ts_addr[x] + 4), dma_word(c.ts_addr[x])};
        if (real'(ts) < c.ts_lo || real'(ts) > c.ts_hi)
          fail($sformatf("%s: record timestamp %0d of channel %0d, expected %0.0f to %0.0f",
                         c.name(), ts, x, c.ts_lo, c.ts_hi));
      end
    `uvm_info("MEM_SB", $sformatf("%s valid: lines %0d and %0d, %0d metadata bytes", c.name(),
                                  c.lines[0], c.lines[1], c.kind.num()), UVM_MEDIUM)
  endfunction

  local function void check_error(csi2rx_dma_cap c, logic [15:0] lvl);
    n_error++;
    `uvm_info("MEM_SB", $sformatf("%s in error (%s), last_valid_line 0x%04h", c.name(), c.why,
                                  lvl), UVM_MEDIUM)
    if (lvl == 16'hFFFF) return;
    for (int x = 0; x < 2; x++) begin
      if (!c.joined[x]) continue;
      if (int'(lvl) >= c.raw[x].size()) begin
        fail($sformatf("%s: last_valid_line %0d, only %0d lines of channel %0d sent", c.name(),
                       lvl, c.raw[x].size(), x));
        continue;
      end
      for (int unsigned i = 0; i <= lvl; i++)
        if (!c.raw[x][i].complete()) begin
          fail($sformatf("%s: line %0d of channel %0d not written, last_valid_line %0d",
                         c.name(), i, x, lvl));
          return;
        end
    end
  endfunction

  local function logic [31:0] dma_word(longint unsigned a);
    return mem.read_word(a);
  endfunction

  local function void fail(string msg);
    n_err++;
    `uvm_error("MEM_SB", msg)
  endfunction

  function void report_phase(uvm_phase phase);
    `uvm_info("MEM_SB", $sformatf({"%0d bursts, %0d bytes checked, %0d buffers valid, %0d in ",
                                   "error, %0d errors"}, n_bursts, n_bytes, n_valid, n_error,
                                  n_err), UVM_LOW)
  endfunction

endclass
