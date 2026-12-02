// File        : csi2_pkt.svh
// Description : CSI-2 v1.3 packets, D-PHY option. A packet is a 4-byte header (Data Identifier,
//               Word Count or short packet data, ECC); a long packet adds the payload and a
//               2-byte CRC footer. ECC follows the parity table of CSI-2 9.5 (24-bit header, ECC
//               bits 7:6 zero), CRC the shift register of 9.6: x^16 + x^12 + x^5 + 1, preset
//               0xFFFF, bytes LSB first, LS byte sent first. Also RAW10 and RAW12 packing, lane
//               distribution and the known-answer check against the examples of the specification.
//               Errors are injected per packet: hdr_flip inverts bits of the 4 header bytes as
//               sent (bit 8k+b is bit b of byte k, byte 3 the ECC), crc_xor inverts bits of the
//               CRC, and trunc removes bytes from the end of the packet. extra bytes follow the
//               footer in the same burst.

typedef logic [7:0] csi2_byte_q_t [$];

localparam logic [5:0] CSI2_DT_FS    = 6'h00;
localparam logic [5:0] CSI2_DT_FE    = 6'h01;
localparam logic [5:0] CSI2_DT_RAW10 = 6'h2B;
localparam logic [5:0] CSI2_DT_RAW12 = 6'h2C;

// ECC parity bits of each header bit D0..D23, CSI-2 9.5 Table 5.
localparam logic [5:0] CSI2_ECC_COL [24] = '{
  6'h07, 6'h0B, 6'h0D, 6'h0E, 6'h13, 6'h15, 6'h16, 6'h19, 6'h1A, 6'h1C, 6'h23, 6'h25,
  6'h26, 6'h29, 6'h2A, 6'h2C, 6'h31, 6'h32, 6'h34, 6'h38, 6'h1F, 6'h2F, 6'h37, 6'h3B
};

// d = {WC MS byte, WC LS byte, Data Identifier}.
function automatic logic [7:0] csi2_ecc(logic [23:0] d);
  logic [5:0] p = '0;
  for (int i = 0; i < 24; i++)
    if (d[i]) p ^= CSI2_ECC_COL[i];
  return {2'b00, p};
endfunction

function automatic logic [15:0] csi2_crc16(csi2_byte_q_t data);
  logic [15:0] crc = 16'hFFFF;
  foreach (data[i])
    for (int b = 0; b < 8; b++)
      crc = (crc[0] ^ data[i][b]) ? ((crc >> 1) ^ 16'h8408) : (crc >> 1);
  return crc;
endfunction

// Four pixels in five bytes: bits 9:2 of each pixel, then a byte of the four bits 1:0, first
// pixel in bits 1:0. The pixel count is a multiple of four.
function automatic csi2_byte_q_t csi2_raw10_pack(logic [9:0] px [$]);
  csi2_byte_q_t q;
  for (int i = 0; i + 3 < px.size(); i += 4) begin
    for (int k = 0; k < 4; k++) q.push_back(px[i + k][9:2]);
    q.push_back({px[i + 3][1:0], px[i + 2][1:0], px[i + 1][1:0], px[i][1:0]});
  end
  return q;
endfunction

// Two pixels in three bytes: bits 11:4 of each pixel, then a byte of the two bits 3:0, first
// pixel in bits 3:0. The pixel count is even.
function automatic csi2_byte_q_t csi2_raw12_pack(logic [11:0] px [$]);
  csi2_byte_q_t q;
  for (int i = 0; i + 1 < px.size(); i += 2) begin
    q.push_back(px[i][11:4]);
    q.push_back(px[i + 1][11:4]);
    q.push_back({px[i + 1][3:0], px[i][3:0]});
  end
  return q;
endfunction

// Byte n goes to lane n mod lanes.
function automatic void csi2_lane_split(csi2_byte_q_t data, int unsigned lanes,
                                        output csi2_byte_q_t lane_q [4]);
  foreach (data[i]) lane_q[i % lanes].push_back(data[i]);
endfunction

// ECC example of CSI-2 9.5 and the CRC examples of 9.6. Returns the number of mismatches.
function automatic int unsigned csi2_known_answers(bit corrupt = 1'b0);
  csi2_byte_q_t crc_in [2];
  logic [15:0]  crc_exp [2] = '{16'h00F0, 16'hE569};
  csi2_byte_q_t empty;
  int unsigned  n_bad = 0;
  logic [7:0]   e;
  logic [15:0]  c;

  crc_in[0] = {8'hFF, 8'h00, 8'h00, 8'h02, 8'hB9, 8'hDC, 8'hF3, 8'h72, 8'hBB, 8'hD4, 8'hB8,
               8'h5A, 8'hC8, 8'h75, 8'hC2, 8'h7C, 8'h81, 8'hF8, 8'h05, 8'hDF, 8'hFF, 8'h00,
               8'h00, 8'h01};
  crc_in[1] = {8'hFF, 8'h00, 8'h00, 8'h00, 8'h1E, 8'hF0, 8'h1E, 8'hC7, 8'h4F, 8'h82, 8'h78,
               8'hC5, 8'h82, 8'hE0, 8'h8C, 8'h70, 8'hD2, 8'h3C, 8'h78, 8'hE9, 8'hFF, 8'h00,
               8'h00, 8'h01};
  // Self-check: a corrupted table must make the check fail.
  if (corrupt) crc_exp[0] ^= 16'h0001;
  e = csi2_ecc({8'h01, 8'hF0, 8'h37});
  if (e !== 8'h3F) begin
    `uvm_error("CSI2_PKT", $sformatf("ECC of 37 F0 01 is %02h, expected 3F", e))
    n_bad++;
  end
  for (int k = 0; k < 2; k++) begin
    c = csi2_crc16(crc_in[k]);
    if (c !== crc_exp[k]) begin
      `uvm_error("CSI2_PKT", $sformatf("CRC example %0d is %04h, expected %04h", k + 1, c,
                                       crc_exp[k]))
      n_bad++;
    end
  end
  c = csi2_crc16(empty);
  if (c !== 16'hFFFF) begin
    `uvm_error("CSI2_PKT", $sformatf("CRC of no payload is %04h, expected FFFF", c))
    n_bad++;
  end
  `uvm_info("CSI2_PKT", $sformatf("ECC and CRC known answers: %0d of 4 match", 4 - n_bad),
            UVM_LOW)
  return n_bad;
endfunction

class csi2_pkt extends uvm_object;

  `uvm_object_utils(csi2_pkt)

  logic [1:0]   vc;
  logic [5:0]   dt;
  logic [15:0]  data;      // short packet data field; a long packet takes its Word Count
  csi2_byte_q_t payload;
  logic [31:0]  hdr_flip;
  logic [15:0]  crc_xor;
  int unsigned  trunc;
  csi2_byte_q_t extra;

  function new(string name = "csi2_pkt");
    super.new(name);
    hdr_flip = '0;
    crc_xor  = '0;
  endfunction

  // Header bits in error among the 30 the receiver checks; bits 7:6 of the ECC byte are not
  // checked. 1 is corrected, 2 is detected.
  function int unsigned ecc_errors();
    return $countones(hdr_flip[29:0]);
  endfunction

  function bit is_short();
    return dt[5:4] == 2'b00;
  endfunction

  function logic [15:0] word_count();
    return is_short() ? data : 16'(payload.size());
  endfunction

  // Bytes in transmission order.
  function csi2_byte_q_t get_bytes();
    csi2_byte_q_t q;
    logic [15:0]  wc  = word_count();
    logic [15:0]  crc;
    logic [23:0]  hdr = {wc[15:8], wc[7:0], vc, dt};
    q = {hdr[7:0], hdr[15:8], hdr[23:16], csi2_ecc(hdr)};
    for (int k = 0; k < 4; k++) q[k] ^= hdr_flip[8 * k +: 8];
    if (!is_short()) begin
      crc = csi2_crc16(payload) ^ crc_xor;
      q   = {q, payload, crc[7:0], crc[15:8]};
    end
    repeat (trunc) if (q.size() > 1) void'(q.pop_back());
    return {q, extra};
  endfunction

  function string convert2string();
    string s = is_short() ? $sformatf("VC%0d DT %02h data %04h", vc, dt, data)
                          : $sformatf("VC%0d DT %02h WC %0d", vc, dt, payload.size());
    if (hdr_flip != '0) s = {s, $sformatf(" header bits %08h inverted", hdr_flip)};
    if (crc_xor != '0)  s = {s, " CRC wrong"};
    if (trunc != 0)     s = {s, $sformatf(" %0d bytes cut", trunc)};
    if (extra.size() != 0) s = {s, $sformatf(" %0d bytes after the footer", extra.size())};
    return s;
  endfunction

endclass

function automatic csi2_pkt csi2_short_pkt(logic [1:0] vc, logic [5:0] dt, logic [15:0] data);
  csi2_pkt p = csi2_pkt::type_id::create("pkt");
  p.vc   = vc;
  p.dt   = dt;
  p.data = data;
  return p;
endfunction

function automatic csi2_pkt csi2_long_pkt(logic [1:0] vc, logic [5:0] dt, csi2_byte_q_t payload);
  csi2_pkt p = csi2_pkt::type_id::create("pkt");
  p.vc      = vc;
  p.dt      = dt;
  p.payload = payload;
  return p;
endfunction
