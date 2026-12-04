// File        : csi2rx_pix.svh
// Description : Pixel lines of the reference model and the conversions between pixels and the
//               bytes of an output line, independent of the bus width.
//               - csi2rx_unpack_line: payload of a RAW10 or RAW12 long packet to pixels as Byte-to-
//                 Pixel Unpacking gives them (MAS 6.6). The payload arrives in words of 4 bytes;
//                 bytes left over at the end of a line are dropped when a whole unit is extracted
//                 on the last word, otherwise they are zero-padded into one unit. Both cases set
//                 err_wc_align.
//               - csi2rx_line_bytes: pixels to the bytes of an output line (MAS 6.10), native
//                 packing (RAW10 4 pixels in 5 bytes, RAW12 2 in 3) or RAW16 (one pixel per 16-bit
//                 word, right-aligned, LS byte first). csi2rx_bytes_to_px is the inverse.
//               - csi2rx_tpg_line: pixels of line y of a Test Pattern Generator frame (MAS 6.7).
//               Pixels are held right-aligned in 16 bits.

typedef logic [15:0] csi2rx_px_q_t [$];

// Line y of a Test Pattern Generator frame of w x h pixels, w a multiple of 4. Eight colour bars,
// along x (vertical bars) or along y (horizontal bars), each band_base = w / 8 (or h / 8) wide,
// the last one taking the remainder. Each pixel carries the component of its Bayer site: R
// where the column and row parities equal cfa[0] and cfa[1], B where both differ, G otherwise.
// A component is 0xFFF when on, 0 when off; RAW10 takes its 10 MS bits.
function automatic csi2rx_px_q_t csi2rx_tpg_line(int unsigned w, int unsigned h, int unsigned y,
                                                 bit horizontal, bit raw10, logic [1:0] cfa);
  csi2rx_px_q_t px;
  int unsigned  base = horizontal ? h / 8 : w / 8;
  for (int unsigned x = 0; x < w; x++) begin
    int unsigned c    = horizontal ? y : x;
    logic [2:0]  band = (c / base > 7) ? 3'd7 : 3'(c / base);
    bit          a    = x[0] ^ cfa[0];
    bit          b    = y[0] ^ cfa[1];
    bit          on   = (!a && !b) ? !band[1] : (a && b) ? !band[0] : !band[2];
    logic [11:0] p12  = on ? 12'hFFF : 12'h000;
    px.push_back(raw10 ? {6'd0, p12[11:2]} : {4'd0, p12});
  end
  return px;
endfunction

// Pixels of one unit of k bytes, k = 5 (RAW10) or 3 (RAW12).
function automatic void csi2rx_unpack_unit(csi2_byte_q_t u, bit raw10, ref csi2rx_px_q_t px);
  if (raw10)
    for (int k = 0; k < 4; k++) px.push_back({6'd0, u[k], u[4][2 * k +: 2]});
  else begin
    px.push_back({4'd0, u[0], u[2][3:0]});
    px.push_back({4'd0, u[1], u[2][7:4]});
  end
endfunction

function automatic void csi2rx_unpack_line(csi2_byte_q_t payload, bit raw10,
                                           output csi2rx_px_q_t px, output bit err);
  int unsigned  k = raw10 ? 5 : 3;
  csi2_byte_q_t work;
  px  = {};
  err = 1'b0;
  for (int unsigned b = 0; b < payload.size(); b += 4) begin
    bit          last  = (b + 4 >= payload.size());
    int unsigned units;
    for (int unsigned i = b; i < b + 4 && i < payload.size(); i++) work.push_back(payload[i]);
    units = work.size() / k;
    if (last && (units == 0 || work.size() % k != 0)) err = 1'b1;
    if (last && units == 0) begin
      while (work.size() < k) work.push_back(8'h00);
      units = 1;
    end
    for (int unsigned u = 0; u < units; u++)
      csi2rx_unpack_unit(work[u * k : u * k + k - 1], raw10, px);
    repeat (units * k) void'(work.pop_front());
  end
endfunction

function automatic csi2_byte_q_t csi2rx_line_bytes(csi2rx_px_q_t px, bit raw10, bit raw16);
  csi2_byte_q_t q;
  if (raw16)
    foreach (px[i]) begin
      q.push_back(px[i][7:0]);
      q.push_back(px[i][15:8]);
    end
  else if (raw10)
    for (int i = 0; i + 3 < px.size(); i += 4) begin
      for (int k = 0; k < 4; k++) q.push_back(px[i + k][9:2]);
      q.push_back({px[i + 3][1:0], px[i + 2][1:0], px[i + 1][1:0], px[i][1:0]});
    end
  else
    for (int i = 0; i + 1 < px.size(); i += 2) begin
      q.push_back(px[i][11:4]);
      q.push_back(px[i + 1][11:4]);
      q.push_back({px[i + 1][3:0], px[i][3:0]});
    end
  return q;
endfunction

// Returns 0 when the byte count is not a whole number of units.
function automatic bit csi2rx_bytes_to_px(csi2_byte_q_t q, bit raw10, bit raw16,
                                          output csi2rx_px_q_t px);
  int unsigned k = raw16 ? 2 : (raw10 ? 5 : 3);
  px = {};
  if (q.size() % k != 0) return 1'b0;
  for (int unsigned i = 0; i < q.size(); i += k)
    if (raw16) px.push_back({q[i + 1], q[i]});
    else       csi2rx_unpack_unit(q[i : i + k - 1], raw10, px);
  return 1'b1;
endfunction

// One image line as the reference model predicts it. The formats are those in force at the
// Frame Start of its frame; stream_on follows the frame gate of the AXI4-Stream Master. cap
// numbers the captures from their lead Frame Start, received at t_cap; opt is set by stream_sb
// when the line may be cut short or not sent, its frame having been aborted.
class csi2rx_pix_line extends uvm_object;

  `uvm_object_utils(csi2rx_pix_line)

  logic [1:0]   vc;
  logic [1:0]   tid;            // exposure index on the stream
  logic [5:0]   dt;
  logic [15:0]  frame_num;
  int unsigned  line;           // line of the frame, from 0
  int unsigned  wc;
  bit           sof;            // first image line of the frame
  bit           err;            // err_wc_align
  csi2rx_px_q_t px;
  bit           stream_on;      // the line is expected on the stream
  bit           stream_raw16;
  bit           dma_raw16;
  int unsigned  cap;
  realtime      t_cap;
  bit           opt;

  function new(string name = "csi2rx_pix_line");
    super.new(name);
  endfunction

  function bit raw10();
    return dt == CSI2_DT_RAW10;
  endfunction

  function string convert2string();
    string s = $sformatf("VC%0d frame %0d line %0d: %s WC %0d, %0d pixels", vc, frame_num, line,
                         raw10() ? "RAW10" : "RAW12", wc, px.size());
    if (sof) s = {s, ", SOF"};
    if (err) s = {s, ", err_wc_align"};
    return s;
  endfunction

endclass

// Abort beat expected on the stream, with the abort request of Control FSM that causes it.
// With skip set it is instead a skip request of Control FSM for the next Long frame, which sends
// no abort beat.
class csi2rx_stream_abort extends uvm_object;

  `uvm_object_utils(csi2rx_stream_abort)

  logic [1:0] tid;
  string      cause;
  bit         skip;

  function new(string name = "csi2rx_stream_abort");
    super.new(name);
  endfunction

endclass

function automatic bit csi2rx_px_equal(csi2rx_px_q_t a, csi2rx_px_q_t b);
  if (a.size() != b.size()) return 1'b0;
  foreach (a[i]) if (a[i] !== b[i]) return 1'b0;
  return 1'b1;
endfunction

function automatic bit csi2rx_bytes_equal(csi2_byte_q_t a, csi2_byte_q_t b);
  if (a.size() != b.size()) return 1'b0;
  foreach (a[i]) if (a[i] !== b[i]) return 1'b0;
  return 1'b1;
endfunction

// One known-answer case; returns 1 on a mismatch.
function automatic bit csi2rx_pix_case(string name, bit raw10, csi2_byte_q_t pay,
                                       csi2rx_px_q_t exp_px, bit exp_err);
  csi2rx_px_q_t px;
  bit           err;
  csi2rx_unpack_line(pay, raw10, px, err);
  if (csi2rx_px_equal(px, exp_px) && err == exp_err) return 1'b0;
  `uvm_error("CSI2RX_PIX", $sformatf("%s: %0d pixels, err_wc_align %b, expected %0d, %b", name,
                                     px.size(), err, exp_px.size(), exp_err))
  return 1'b1;
endfunction

// Unpacking against the bit layouts and the line-end cases of MAS 6.6, and the round trip
// through the transmitter packing and csi2rx_line_bytes. Returns the number of mismatches.
function automatic int unsigned csi2rx_pix_known_answers();
  csi2_byte_q_t pay;
  csi2rx_px_q_t ex;
  int unsigned  n_bad = 0;
  int unsigned  n     = 6;
  logic [9:0]   p10 [$];
  logic [11:0]  p12 [$];

  pay = {8'h01, 8'h02, 8'h03, 8'h04, 8'hE4};
  ex = {16'h004, 16'h009, 16'h00E, 16'h013};
  n_bad += csi2rx_pix_case("RAW10 unit", 1'b1, pay, ex, 1'b0);
  pay = {8'h01, 8'h02, 8'h03, 8'h04, 8'hE4, 8'h05, 8'h06, 8'h07};
  n_bad += csi2rx_pix_case("RAW10 WC 8", 1'b1, pay, ex, 1'b1);
  pay = {8'h01, 8'h02, 8'h03, 8'h04, 8'hE4, 8'h11, 8'h22, 8'h33, 8'h44};
  ex = {ex, 16'h044, 16'h088, 16'h0CC, 16'h110};
  n_bad += csi2rx_pix_case("RAW10 WC 9", 1'b1, pay, ex, 1'b1);
  pay = {8'h01, 8'h02, 8'h03, 8'h04};
  ex = {16'h004, 16'h008, 16'h00C, 16'h010};
  n_bad += csi2rx_pix_case("RAW10 WC 4", 1'b1, pay, ex, 1'b1);
  pay = {8'hAB, 8'hCD, 8'h21};
  ex = {16'hAB1, 16'hCD2};
  n_bad += csi2rx_pix_case("RAW12 unit", 1'b0, pay, ex, 1'b0);
  pay = {8'hAB, 8'hCD, 8'h21, 8'h12, 8'h34};
  ex = {ex, 16'h120, 16'h340};
  n_bad += csi2rx_pix_case("RAW12 WC 5", 1'b0, pay, ex, 1'b1);

  repeat (8) p10.push_back(10'($urandom_range(1023)));
  repeat (6) p12.push_back(12'($urandom_range(4095)));
  for (int f = 0; f < 2; f++) begin
    bit raw10;
    raw10 = (f == 0);
    ex    = {};
    if (raw10) begin
      pay = csi2_raw10_pack(p10);
      foreach (p10[i]) ex.push_back(16'(p10[i]));
    end
    else begin
      pay = csi2_raw12_pack(p12);
      foreach (p12[i]) ex.push_back(16'(p12[i]));
    end
    n++;
    n_bad += csi2rx_pix_case(raw10 ? "RAW10 round trip" : "RAW12 round trip", raw10, pay, ex,
                             1'b0);
    for (int r = 0; r < 2; r++) begin
      csi2rx_px_q_t back;
      csi2_byte_q_t b = csi2rx_line_bytes(ex, raw10, r == 1);
      n++;
      if (!csi2rx_bytes_to_px(b, raw10, r == 1, back) || !csi2rx_px_equal(back, ex) ||
          (r == 0 && !csi2rx_bytes_equal(b, pay)) || (r == 1 && b.size() != 2 * ex.size())) begin
        `uvm_error("CSI2RX_PIX", $sformatf("%s %s line bytes do not match",
                                           raw10 ? "RAW10" : "RAW12", r ? "RAW16" : "native"))
        n_bad++;
      end
    end
  end
  `uvm_info("CSI2RX_PIX", $sformatf("pixel unpacking known answers: %0d of %0d match", n - n_bad,
                                    n), UVM_LOW)
  return n_bad;
endfunction
