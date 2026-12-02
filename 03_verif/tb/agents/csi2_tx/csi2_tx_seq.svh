// File        : csi2_tx_seq.svh
// Description : csi2_tx sequences.
//               csi2_tx_clock_seq  clock lane into High-Speed mode (hs = 1) or back to LP-11
//               csi2_tx_frame_seq  one RAW10 or RAW12 frame: Frame Start, height lines of width
//                                  pixels, Frame End, each packet in its own burst
//               csi2_tx_pkt_seq    one packet, with errors

class csi2_tx_clock_seq extends uvm_sequence #(csi2_tx_item);

  `uvm_object_utils(csi2_tx_clock_seq)

  bit hs = 1'b1;

  function new(string name = "csi2_tx_clock_seq");
    super.new(name);
  endfunction

  task body();
    req = csi2_tx_item::type_id::create("req");
    start_item(req);
    req.kind = hs ? CSI2_TX_CLK_HS : CSI2_TX_CLK_LP;
    finish_item(req);
  endtask

endclass

// Pixels are random. gap_ns of LP-11 follows each packet, frame_gap_ns follows the Frame End.
// The packets sent are kept in pkts.
class csi2_tx_frame_seq extends uvm_sequence #(csi2_tx_item);

  `uvm_object_utils(csi2_tx_frame_seq)

  logic [1:0]  vc           = 2'd0;
  logic [5:0]  dt           = CSI2_DT_RAW10;
  logic [15:0] frame_num    = 16'd1;
  int unsigned width        = 256;     // RAW10: multiple of 4; RAW12: even
  int unsigned height       = 16;
  realtime     gap_ns       = 1000.0;
  realtime     frame_gap_ns = 2000.0;
  csi2_pkt     pkts [$];

  function new(string name = "csi2_tx_frame_seq");
    super.new(name);
  endfunction

  task body();
    bit    raw10 = (dt == CSI2_DT_RAW10);
    string fmt   = raw10 ? "RAW10" : "RAW12";
    if (!(dt inside {CSI2_DT_RAW10, CSI2_DT_RAW12}))
      `uvm_fatal("CSI2_TX", $sformatf("frame Data Type %02h is not RAW10 or RAW12", dt))
    if (width == 0 || width % (raw10 ? 4 : 2) != 0)
      `uvm_fatal("CSI2_TX", $sformatf("%s frame width %0d is not a multiple of %0d", fmt, width,
                                      raw10 ? 4 : 2))
    pkts = {};
    send(csi2_short_pkt(vc, CSI2_DT_FS, frame_num), gap_ns);
    for (int unsigned y = 0; y < height; y++) begin
      logic [9:0]  px10 [$];
      logic [11:0] px12 [$];
      if (raw10) begin
        repeat (width) px10.push_back(10'($urandom_range(1023)));
        send(csi2_long_pkt(vc, dt, csi2_raw10_pack(px10)), gap_ns);
      end
      else begin
        repeat (width) px12.push_back(12'($urandom_range(4095)));
        send(csi2_long_pkt(vc, dt, csi2_raw12_pack(px12)), gap_ns);
      end
    end
    send(csi2_short_pkt(vc, CSI2_DT_FE, frame_num), frame_gap_ns);
    `uvm_info("CSI2_TX", $sformatf("frame %0d sent on VC%0d: %s %0d x %0d", frame_num, vc, fmt,
                                   width, height), UVM_LOW)
  endtask

  local task send(csi2_pkt p, realtime gap);
    req = csi2_tx_item::type_id::create("req");
    start_item(req);
    req.kind   = CSI2_TX_PKT;
    req.pkt    = p;
    req.gap_ns = gap;
    finish_item(req);
    pkts.push_back(p);
  endtask

endclass

// One packet in its own burst, with the errors of the item: SoT errors set per lane here, header,
// CRC and length errors set in pkt.
// One deskew calibration burst of n_bytes byte clocks, PPI mode only.
class csi2_tx_deskew_seq extends uvm_sequence #(csi2_tx_item);

  `uvm_object_utils(csi2_tx_deskew_seq)

  int unsigned n_bytes = 128;
  realtime     gap_ns  = 1000.0;

  function new(string name = "csi2_tx_deskew_seq");
    super.new(name);
  endfunction

  task body();
    req = csi2_tx_item::type_id::create("req");
    start_item(req);
    req.kind         = CSI2_TX_DESKEW;
    req.deskew_bytes = n_bytes;
    req.gap_ns       = gap_ns;
    finish_item(req);
  endtask

endclass

class csi2_tx_pkt_seq extends uvm_sequence #(csi2_tx_item);

  `uvm_object_utils(csi2_tx_pkt_seq)

  csi2_pkt    pkt;
  realtime    gap_ns       = 1000.0;
  logic [3:0] err_sot      = '0;
  logic [3:0] err_sot_hold = '0;
  logic [3:0] err_sync     = '0;
  logic [3:0] err_sync_data = '0;
  int unsigned skew [4];

  function new(string name = "csi2_tx_pkt_seq");
    super.new(name);
  endfunction

  task body();
    req = csi2_tx_item::type_id::create("req");
    start_item(req);
    req.kind         = CSI2_TX_PKT;
    req.pkt          = pkt;
    req.gap_ns       = gap_ns;
    req.err_sot      = err_sot;
    req.err_sot_hold = err_sot_hold;
    req.err_sync     = err_sync;
    req.err_sync_data = err_sync_data;
    req.skew          = skew;
    finish_item(req);
  endtask

endclass
