// File        : csi2rx_evt.svh
// Description : One event predicted by csi2rx_ctrl_model for irq_checker. id is the IRQ_STATUS
//               bit it sets, or one of the ids below for an event with no flag of its own. The
//               event occurs between t_lo and t_hi; with may set it can also not occur, with multi
//               set it can set its flag again after a clear. value is the new ERROR_CAPTURE for
//               CSI2RX_EV_ECAP. Bits 4, 5, 6, 14 and 19 and
//               CSI2RX_EV_PACKET also advance their counter.

typedef enum int unsigned {
  CSI2RX_EV_PACKET  = 24,   // PACKET_COUNT
  CSI2RX_EV_CAPTURE = 25,   // FRAME_COUNT: a capture ended
  CSI2RX_EV_ECAP    = 26    // ERROR_CAPTURE takes value
} csi2rx_ev_id_e;

typedef enum int unsigned {
  CSI2RX_PRESET_ECC_1BIT, CSI2RX_PRESET_ECC_2BIT, CSI2RX_PRESET_CRC, CSI2RX_PRESET_FRAME_DROP,
  CSI2RX_PRESET_LANE_ABORT, CSI2RX_PRESET_PACKET, CSI2RX_PRESET_SLVERR, CSI2RX_PRESET_DECERR,
  CSI2RX_PRESET_TS_NS, CSI2RX_PRESET_FB_OVERFLOW
} csi2rx_preset_e;

localparam string CSI2RX_IRQ_NAME [24] = '{
  "frame_level_err_vc0", "frame_sync_err_vc0", "frame_level_err_vc1", "frame_sync_err_vc1",
  "crc_error", "ecc_1bit_error", "ecc_2bit_error", "unsupported_dt", "wc_corruption",
  "sot_error", "sot_sync_error", "stop_state", "line_buffer_full", "buffer_overflow",
  "frame_dropped", "frame_received", "buf_done_ok", "buf_done_err", "axi_write_error",
  "lane_align_abort", "resolution_mismatch", "err_wc_align", "fmtbridge_overflow",
  "frame_num_seq_err"
};

function automatic string csi2rx_ev_name(int unsigned id);
  if (id < 24) return CSI2RX_IRQ_NAME[id];
  case (id)
    CSI2RX_EV_PACKET:  return "long packet";
    CSI2RX_EV_CAPTURE: return "capture end";
    default:           return "ERROR_CAPTURE";
  endcase
endfunction

class csi2rx_evt extends uvm_object;

  `uvm_object_utils(csi2rx_evt)

  int unsigned id;
  realtime     t_lo;
  realtime     t_hi;
  bit          may;
  bit          multi;
  logic [31:0] value;
  string       what;
  // Matching state, kept by irq_checker.
  bit          flag_seen;
  bit          cnt_seen;

  function new(string name = "csi2rx_evt");
    super.new(name);
  endfunction

  function bit has_counter();
    return id inside {4, 5, 6, 14, 19, CSI2RX_EV_PACKET, CSI2RX_EV_CAPTURE};
  endfunction

  function string convert2string();
    string s = $sformatf("%s (%s) between %0.3f and %0.3f us", csi2rx_ev_name(id), what,
                         t_lo / 1000.0, t_hi / 1000.0);
    if (id == CSI2RX_EV_ECAP) s = {s, $sformatf(", value 0x%08h", value)};
    return may ? {s, ", may not occur"} : s;
  endfunction

endclass
