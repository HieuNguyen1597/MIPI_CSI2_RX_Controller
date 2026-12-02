// File        : csi2rx_dma_cap.svh
// Description : One capture held by a DMA buffer, from its claim: the settings sampled at the
//               claim, the channels that joined it, and the bytes expected in memory.
//               - RAW region: one csi2rx_dma_line per line written, at its address, with the
//                 bytes written since the claim marked by mem_sb.
//               - Metadata areas: bytes with their addresses. kind 0: the byte must be written
//                 with this value; 1: it must be written, its value is checked elsewhere (the
//                 record timestamp); 2: it may be written with any value (embedded payload after
//                 a loss upstream). written holds the addresses written since the claim.

typedef enum {
  DMA_ST_FREE, DMA_ST_WRITE, DMA_ST_ABORT, DMA_ST_SW_VALID, DMA_ST_SW_ERROR
} csi2rx_dma_st_e;

// Record fields that Frame Context & Metadata Capture takes from the channel at its close.
typedef struct {
  logic [1:0]  vc;
  logic [13:0] fid;
  bit          aborted;
  bit          fnum_err;
  bit          w_mm;
  bit          h_mm;
  logic [15:0] line_count;
  logic [15:0] byte_count;
  logic [5:0]  dt;
} csi2rx_rec_t;

class csi2rx_dma_line extends uvm_object;

  `uvm_object_utils(csi2rx_dma_line)

  longint unsigned addr;
  logic [7:0]      d [];
  bit              w [];

  function new(string name = "csi2rx_dma_line");
    super.new(name);
  endfunction

  function bit complete();
    foreach (w[i]) if (!w[i]) return 1'b0;
    return 1'b1;
  endfunction

endclass

class csi2rx_dma_cap extends uvm_object;

  `uvm_object_utils(csi2rx_dma_cap)

  int unsigned     b;
  int unsigned     n;          // claim number of the test, for the messages
  logic [13:0]     fid;
  realtime         t_claim;
  // Settings sampled at the claim
  longint unsigned base;
  longint unsigned size;
  longint unsigned msize;
  int unsigned     bpl;
  int unsigned     stride;
  int unsigned     mbl;        // max_burst_len after the clamp
  logic [3:0]      qos;
  logic [2:0]      prot;
  bit              policy;
  logic [31:0]     record_id;
  // Channels
  bit              joined [2];
  bit              rec_seen [2];
  int unsigned     rec_lines [2];
  int unsigned     lines [2];
  bit              moved [2];
  bit              ended;
  int unsigned     pay_word [2];
  // Timestamp window of the lead Frame Start, in ns of the timestamp counter, and where the
  // record of each channel holds it.
  realtime         ts_lo, ts_hi;
  bit              ts_known;
  longint unsigned ts_addr [2];
  // Expected bytes
  csi2rx_dma_line  raw [2][$];
  logic [7:0]      exp [longint unsigned];
  byte unsigned    kind [longint unsigned];
  bit              written [longint unsigned];
  string           why;        // abort cause
  // Write responses: the RAW bursts answered OKAY before the first error response of the
  // buffer, which gives bufN_last_valid_line, and the buf_done_ok event predicted for it.
  bit              axi_err;
  longint unsigned ok_lo [$];
  longint unsigned ok_hi [$];
  csi2rx_evt       ev_done;

  function new(string name = "csi2rx_dma_cap");
    super.new(name);
  endfunction

  // Every byte of line l written by a burst answered OKAY.
  function bit line_ok(csi2rx_dma_line l);
    longint unsigned a = l.addr;
    longint unsigned e = l.addr + l.d.size();
    bit              grown;
    do begin
      grown = 1'b0;
      foreach (ok_lo[i])
        if (ok_lo[i] <= a && ok_hi[i] > a) begin
          a     = ok_hi[i];
          grown = 1'b1;
        end
    end while (grown && a < e);
    return a >= e;
  endfunction

  // bufN_last_valid_line: the last line, counted from 0, up to which every line of each channel
  // that joined was written with OKAY; the smaller value over the channels, 0xFFFF for none.
  function logic [15:0] last_ok_line();
    int m = 'hFFFF;
    for (int x = 0; x < 2; x++) begin
      int n = 0;
      if (!joined[x]) continue;
      while (n < raw[x].size() && line_ok(raw[x][n])) n++;
      if (n == 0) return 16'hFFFF;
      if (n - 1 < m) m = n - 1;
    end
    return 16'(m);
  endfunction

  function longint unsigned raw_base(bit x);
    return base + (x ? size : 0);
  endfunction

  function longint unsigned meta_base(bit x);
    return base + 2 * size + (x ? msize : 0);
  endfunction

  function longint unsigned end_addr();
    return base + 2 * (size + msize);
  endfunction

  function bit holds(longint unsigned a);
    return a >= base && a < end_addr();
  endfunction

  // Line of the RAW region holding a, or null; off is the byte of that line.
  function csi2rx_dma_line line_at(longint unsigned a, output int unsigned off);
    longint unsigned r;
    bit              x;
    longint unsigned i;
    off = 0;
    if (a < base || a >= base + 2 * size || stride == 0) return null;
    x = (a >= base + size);
    r = a - raw_base(x);
    i = r / stride;
    if (i >= raw[x].size() || r - i * stride >= raw[x][i].d.size()) return null;
    off = int'(r - i * stride);
    return raw[x][i];
  endfunction

  function void expect_byte(longint unsigned a, logic [7:0] v, byte unsigned k = 0);
    exp[a]  = v;
    kind[a] = k;
  endfunction

  function string name();
    return $sformatf("buffer %0d (claim %0d, frame_id %0d)", b, n, fid);
  endfunction

endclass
