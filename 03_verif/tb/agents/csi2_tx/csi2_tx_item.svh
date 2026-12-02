// File        : csi2_tx_item.svh
// Description : One transmitter action: clock lane into High-Speed mode or back to LP-11, or one
//               packet in its own HS burst on the data lanes, followed by gap_ns of LP-11.
//               Start-of-Transmission errors, one bit per lane, PPI mode only: err_sot gives one
//               errsoths pulse with rxsynchs, err_sot_hold holds errsoths high for the whole burst,
//               and err_sync gives errsotsynchs instead of rxsynchs, with no byte on that lane
//               unless err_sync_data is also set for it. skew delays lane x by skew[x] byte
//               clocks, PPI mode only. A deskew item is one deskew calibration burst of
//               deskew_bytes byte clocks on the lanes in use, PPI mode only.

class csi2_tx_item extends uvm_sequence_item;

  `uvm_object_utils(csi2_tx_item)

  csi2_tx_kind_e kind   = CSI2_TX_CLK_HS;
  csi2_pkt       pkt;
  realtime       gap_ns = 1000.0;
  logic [3:0]    err_sot      = '0;
  logic [3:0]    err_sot_hold = '0;
  logic [3:0]    err_sync     = '0;
  logic [3:0]    err_sync_data = '0;
  int unsigned   skew [4];
  int unsigned   deskew_bytes  = 128;

  function new(string name = "csi2_tx_item");
    super.new(name);
  endfunction

  function string convert2string();
    case (kind)
      CSI2_TX_CLK_HS: return "clock lane to HS";
      CSI2_TX_CLK_LP: return "clock lane to LP-11";
      CSI2_TX_DESKEW: return $sformatf("deskew burst of %0d byte clocks", deskew_bytes);
      default: ;
    endcase
    if ((err_sot | err_sot_hold | err_sync) == '0) return {"packet ", pkt.convert2string()};
    if (err_sync_data != '0)
      return $sformatf("packet %s, errsoths %b, held %b, errsotsynchs %b with bytes %b",
                       pkt.convert2string(), err_sot, err_sot_hold, err_sync, err_sync_data);
    return $sformatf("packet %s, errsoths %b, held %b, errsotsynchs %b", pkt.convert2string(),
                     err_sot, err_sot_hold, err_sync);
  endfunction

endclass

// Bytes of one burst per lane, as given to the pad driver; published when the burst starts. A
// deskew burst has deskew set, no packet and no byte.
class csi2_tx_burst extends uvm_object;

  `uvm_object_utils(csi2_tx_burst)

  int unsigned  idx;
  int unsigned  lanes;
  csi2_pkt      pkt;
  csi2_byte_q_t lane_bytes [4];
  realtime      t_start;
  realtime      t_end;      // estimated return of the lanes to LP-11
  logic [3:0]   err_sot;
  logic [3:0]   err_sot_hold;
  logic [3:0]   err_sync;
  logic [3:0]   err_sync_data;
  int unsigned  trail_lo;   // trailing bytes on the lane with the most bytes
  int unsigned  trail_hi;
  int unsigned  skew [4];   // delay of each lane in byte clocks
  bit           deskew;

  function new(string name = "csi2_tx_burst");
    super.new(name);
  endfunction

endclass
