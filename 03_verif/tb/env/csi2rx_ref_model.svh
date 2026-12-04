// File        : csi2rx_ref_model.svh
// Description : Reference model of the pixel path. Takes the packets sent by csi2_tx and
//               publishes on line_ap each image line the core forwards, with its pixels:
//               - per Virtual Channel, a Frame Start opens a frame (also over an open one) and a
//                 Frame End closes it; a RAW10 or RAW12 long packet is forwarded only inside an
//                 open frame of VC0 or VC1 (MAS 6.5);
//               - the first image line after a Frame Start carries the start of frame;
//               - pixels and err_wc_align as Byte-to-Pixel Unpacking gives them (csi2rx_pix.svh).
//               The formats of the frame are read from the register model at its Frame Start.
//               TID = VC, swapped by vc_exposure_map. A burst discarded by Lane Management and a
//               packet with an uncorrectable header are not seen.
//               Frame gate of the AXI4-Stream Master (MAS 6.14), one pass bit per TID, updated on
//               the first line of a frame: TID 0 passes when core_enable and axis_enable are set
//               and no skip is armed, which the line then clears; TID 1 passes when they are set
//               and TID 0 passes. An abort request (cut_export, from csi2rx_ctrl_model, or a fall
//               of axis_enable) clears both bits, and so does axis_enable at 0; a skip request
//               (cut_export with skip set) arms the skip of TID 0. Reset and soft_reset set both
//               bits and clear the skip. A line is expected on the stream when the pass bit of
//               its TID and core_enable are set. Lines of a frame open at an abort request and
//               published before it are handled by stream_sb.
//               Abort beats: a fall of axis_enable makes Control FSM request one abort beat on each
//               exposure of the sensor path, TID 0 then TID 1 (MAS 6.12), unless soft_reset holds
//               the stream path. The fall is taken from the register model after each AXI4-Lite
//               write and published on abort_ap. soft_reset closes the open frames.
//               Test Pattern Generator (MAS 6.7, 6.8): at each Frame Start of the generator that
//               TPG Mux delivers (tpg_fs of VC0 with active_sel set, taken from the core), every
//               line of the frame is published at once: tpg_height rows of tpg_width rounded down
//               to a multiple of 4 pixels, RAW10 or RAW12, with the pattern and the Bayer order,
//               all read from the register model at that Frame Start; with tpg_dual_vc_en, row y
//               of VC0 then row y of VC1. A line of the sensor while the generator is selected is
//               not modelled.
//               Not modelled: packets with other errors and Word Count 0.
//               cg_geom is sampled on every line forwarded and at every Frame End of an open frame.

`uvm_analysis_imp_decl(_axil)
`uvm_analysis_imp_decl(_cut)

class csi2rx_ref_model extends uvm_subscriber #(csi2_tx_burst);

  `uvm_component_utils(csi2rx_ref_model)

  uvm_analysis_imp_axil #(axil_item, csi2rx_ref_model)          axil_export;
  uvm_analysis_imp_cut #(csi2rx_stream_abort, csi2rx_ref_model) cut_export;
  uvm_analysis_port #(csi2rx_pix_line)                 line_ap;
  uvm_analysis_port #(csi2rx_stream_abort)             abort_ap;
  csi2rx_reg_block                                     ral;
  virtual csi2rx_tap_if                                tap;
  // Frame Starts of the generator delivered, and the sys_clk cycle of the last one on VC0.
  int unsigned                                         n_tpg;
  longint unsigned                                     tpg_cycle;
  event                                                tpg_fs_ev;

  local bit          open [2];
  local bit          sof_pend [2];
  local logic [15:0] frame_num [2];
  local int unsigned n_line [2];
  local bit          pass [2];
  local bit          skip_arm;
  local int unsigned cap_n;
  local realtime     t_cap;
  local bit          stream_raw16 [2];
  local bit          dma_raw16 [2];
  local int unsigned n_lines, n_frames, n_aborts;
  local bit          axis_en_q = 1'b1;
  local event        reg_written;

  // cg_geom sample values. unit_rem is WC mod the unit size, 0 to 2 for RAW12 and 3 to 7 for
  // RAW10 (remainder + 3); wc_mod4 is {RAW10, WC mod 4}.
  local bit          cov_frame;
  local int unsigned cov_unit_rem;
  local int unsigned cov_wc_mod4;
  local int unsigned cov_wc;
  local bit          cov_err;
  local int unsigned cov_height;

  covergroup cg_geom;
    option.per_instance = 1;
    cp_unit_rem: coverpoint cov_unit_rem iff (!cov_frame) {
      bins raw12[] = {[0:2]};
      bins raw10[] = {[3:7]};
    }
    cp_wc_mod4: coverpoint cov_wc_mod4 iff (!cov_frame) {
      bins raw12[] = {[0:3]};
      bins raw10[] = {[4:7]};
    }
    cp_err: coverpoint cov_err iff (!cov_frame);
    cp_wc: coverpoint cov_wc iff (!cov_frame) {
      bins short   = {[1:63]};
      bins regular = {[64:2047]};
      bins long    = {[2048:65535]};
    }
    cp_height: coverpoint cov_height iff (cov_frame) {
      bins one     = {1};
      bins short   = {[2:64]};
      bins tall    = {[65:65535]};
    }
  endgroup

  function new(string name, uvm_component parent);
    super.new(name, parent);
    cg_geom = new();
    pass    = '{default: 1'b1};
  endfunction

  function void build_phase(uvm_phase phase);
    super.build_phase(phase);
    line_ap     = new("line_ap", this);
    abort_ap    = new("abort_ap", this);
    axil_export = new("axil_export", this);
    cut_export  = new("cut_export", this);
  endfunction

  // Abort request of Control FSM, or a skip request.
  function void write_cut(csi2rx_stream_abort t);
    if (t.skip) skip_arm = 1'b1;
    else pass = '{default: 1'b0};
  endfunction

  // Triggered by the monitor; the register model has been updated when run_phase resumes.
  function void write_axil(axil_item t);
    if (t.kind == AXIL_WRITE) -> reg_written;
  endfunction

  task run_phase(uvm_phase phase);
    if (tap != null)
      fork
        watch_tpg();
      join_none
    forever begin
      bit en;
      @(reg_written);
      en = (ral.stream_config.axis_enable.get_mirrored_value() == 1);
      if (!en) pass = '{default: 1'b0};
      if (ral.core_config.soft_reset.get_mirrored_value() == 1) begin
        open     = '{default: 1'b0};
        pass     = '{default: 1'b1};
        skip_arm = 1'b0;
      end
      if (axis_en_q && !en && ral.core_config.soft_reset.get_mirrored_value() == 0)
        for (int k = 0; k < 2; k++) begin
          csi2rx_stream_abort a = csi2rx_stream_abort::type_id::create("abort");
          a.tid   = 2'(k);
          a.cause = "axis_enable cleared";
          n_aborts++;
          abort_ap.write(a);
        end
      axis_en_q = en;
    end
  endtask

  function void write(csi2_tx_burst t);
    csi2_pkt p = t.pkt;
    bit      vc;
    if (p == null || p.vc > 2'd1 || t.err_sync != '0 || p.ecc_errors() > 1) return;
    vc = p.vc[0];
    case (p.dt)
      CSI2_DT_FS: frame_start(vc, p.data);
      CSI2_DT_FE: if (open[vc]) begin
        open[vc]     = 1'b0;
        cov_frame    = 1'b1;
        cov_height   = n_line[vc];
        cg_geom.sample();
      end
      CSI2_DT_RAW10, CSI2_DT_RAW12: if (open[vc] && p.payload.size() > 0) image_line(p);
      default: ;
    endcase
  endfunction

  local function void frame_start(bit vc, logic [15:0] num);
    open[vc]         = 1'b1;
    sof_pend[vc]     = 1'b1;
    frame_num[vc]    = num;
    n_line[vc]       = 0;
    if ((vc ^ swap()) == 1'b0) begin
      cap_n++;
      t_cap = $realtime;
    end
    stream_raw16[vc] = ral.stream_config.stream_format.get_mirrored_value() == 1;
    dma_raw16[vc]    = ral.dma_control.dma_format.get_mirrored_value() == 1;
    n_frames++;
  endfunction

  local function void image_line(csi2_pkt p);
    csi2rx_pix_line l     = csi2rx_pix_line::type_id::create("line");
    bit             vc    = p.vc[0];
    bit             tid   = vc ^ swap();
    if (tap != null && tap.active_sel === 1'b1)
      `uvm_error("REF_MODEL", "sensor line with the Test Pattern Generator selected")
    if (sof_pend[vc]) gate(tid);
    l.vc           = p.vc;
    l.tid          = {1'b0, tid};
    l.dt           = p.dt;
    l.frame_num    = frame_num[vc];
    l.line         = n_line[vc]++;
    l.wc           = p.payload.size();
    l.sof          = sof_pend[vc];
    l.stream_on    = pass[tid] && ral.core_config.core_enable.get_mirrored_value() == 1;
    l.cap          = cap_n;
    l.t_cap        = t_cap;
    l.stream_raw16 = stream_raw16[vc];
    l.dma_raw16    = dma_raw16[vc];
    sof_pend[vc]   = 1'b0;
    csi2rx_unpack_line(p.payload, l.raw10(), l.px, l.err);
    n_lines++;
    cov_frame    = 1'b0;
    cov_unit_rem = l.raw10() ? 3 + l.wc % 5 : l.wc % 3;
    cov_wc_mod4  = (l.raw10() ? 4 : 0) + l.wc % 4;
    cov_wc       = l.wc;
    cov_err      = l.err;
    cg_geom.sample();
    `uvm_info("REF_MODEL", l.convert2string(), UVM_HIGH)
    line_ap.write(l);
  endfunction

  // ------------------------------------------------------------------------------------------
  // Test Pattern Generator
  // ------------------------------------------------------------------------------------------

  local task watch_tpg();
    longint unsigned n;
    forever begin
      @(posedge tap.clk);
      n++;
      if (tap.sys_resetn !== 1'b1 || tap.active_sel !== 1'b1 || tap.tpg_fs !== 1'b1 ||
          tap.tpg_fvc[1] !== 1'b0)
        continue;
      if (tap.tpg_fvc[0] == 1'b0) tpg_cycle = n;
      tpg_frame(tap.tpg_fvc[0]);
      n_tpg++;
      -> tpg_fs_ev;
    end
  endtask

  // The lines of a frame are published at its VC0 Frame Start, in the order the generator sends
  // them: with two channels, row y of VC0 then row y of VC1. The settings are those at that
  // Frame Start.
  local function void tpg_frame(bit vc);
    int unsigned w     = 32'(ral.tpg_resolution.tpg_width.get_mirrored_value()) & ~32'd3;
    int unsigned h     = 32'(ral.tpg_resolution.tpg_height.get_mirrored_value());
    bit          hor   = ral.tpg_control.tpg_pattern.get_mirrored_value() == 1;
    bit          raw10 = ral.tpg_control.tpg_pixel_format.get_mirrored_value() == 1;
    logic [1:0]  cfa   = 2'(ral.tpg_control.tpg_cfa_order.get_mirrored_value());
    bit          dual  = ral.tpg_control.tpg_dual_vc_en.get_mirrored_value() == 1;
    if (vc == 1'b1) return;
    cap_n++;
    t_cap = $realtime;
    for (int c = 0; c < 2; c++) begin
      stream_raw16[c] = ral.stream_config.stream_format.get_mirrored_value() == 1;
      dma_raw16[c]    = ral.dma_control.dma_format.get_mirrored_value() == 1;
    end
    gate(swap());
    if (dual) gate(!swap());
    `uvm_info("REF_MODEL", $sformatf("TPG frame %0d x %0d %s, %s bars, CFA %b, %0d channels", w,
                                     h, raw10 ? "RAW10" : "RAW12",
                                     hor ? "horizontal" : "vertical", cfa, dual ? 2 : 1),
              UVM_MEDIUM)
    for (int unsigned y = 0; y < h; y++)
      for (int c = 0; c <= int'(dual); c++) begin
        csi2rx_pix_line l   = csi2rx_pix_line::type_id::create("line");
        bit             tid = c[0] ^ swap();
        l.vc           = 2'(c);
        l.tid          = {1'b0, tid};
        l.dt           = raw10 ? CSI2_DT_RAW10 : CSI2_DT_RAW12;
        l.line         = y;
        l.wc           = raw10 ? w * 5 / 4 : w * 3 / 2;
        l.sof          = (y == 0);
        l.px           = csi2rx_tpg_line(w, h, y, hor, raw10, cfa);
        l.stream_on    = pass[tid] && ral.core_config.core_enable.get_mirrored_value() == 1;
        l.cap          = cap_n;
        l.t_cap        = t_cap;
        l.stream_raw16 = stream_raw16[c];
        l.dma_raw16    = dma_raw16[c];
        n_lines++;
        line_ap.write(l);
      end
    n_frames += dual ? 2 : 1;
  endfunction

  local function bit swap();
    return ral.protocol_config.vc_exposure_map.get_mirrored_value() == 1;
  endfunction

  // Pass bit of tid at the first line of its frame.
  local function void gate(bit tid);
    bit en = ral.core_config.core_enable.get_mirrored_value() == 1 &&
             ral.stream_config.axis_enable.get_mirrored_value() == 1;
    if (tid == 1'b1) pass[1] = en && pass[0];
    else if (!en) pass[0] = 1'b0;
    else begin
      pass[0]  = !skip_arm;
      skip_arm = 1'b0;
    end
  endfunction

  function void report_phase(uvm_phase phase);
    `uvm_info("REF_MODEL", $sformatf("%0d frames, %0d image lines forwarded, %0d abort beats",
                                     n_frames, n_lines, n_aborts), UVM_LOW)
  endfunction

endclass
