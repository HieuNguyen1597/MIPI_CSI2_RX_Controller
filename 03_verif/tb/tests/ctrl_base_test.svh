// File        : ctrl_base_test.svh
// Description : Base of the tests of interrupts, status registers, packets, captures and resets:
//               bring-up of MAS 9.1 (steps 1 to 13) on +LANES lanes with the DMA path disabled
//               (enabled by a test that sets dma_on and its settings in setup_vseq()),
//               then register access, single packets with errors, frames of RAW10 or RAW12
//               lines on VC0 and VC1 with a running frame number per channel, the clock lane,
//               soft_reset and the generic short packet FIFO. A test with ppi_only cleared also
//               runs in PHY mode; it then sends no SoT error.

class ctrl_base_test extends base_test;

  `uvm_component_utils(ctrl_base_test)

  csi2rx_bringup_vseq vseq;
  int unsigned        frame_w = 64;
  int unsigned        frame_h = 4;
  bit                 vc_map;      // vc_exposure_map of the bring-up
  bit                 ppi_only = 1'b1;
  bit                 dma_on;
  logic [15:0]        fnum;        // last frame number sent on VC0
  logic [15:0]        fnum1;       // and on VC1
  int unsigned        n_fail;

  function new(string name, uvm_component parent);
    super.new(name, parent);
  endfunction

  function void build_phase(uvm_phase phase);
    super.build_phase(phase);
    if (ppi_only && cfg.phy_mode) `uvm_fatal("CFG", {get_type_name(), " runs in PPI mode"})
  endfunction

  function void report_phase(uvm_phase phase);
    super.report_phase(phase);
    `uvm_info(get_type_name(), $sformatf("%0d test checks failed", n_fail), UVM_LOW)
  endfunction

  // Bring-up with the interrupt enables of irq_mask, or of +IRQ_ENABLE=<hex> when given, the
  // stream path on when axis_on is set.
  protected task bring_up(logic [23:0] irq_mask, bit axis_on);
    logic [31:0] en;
    if ($value$plusargs("IRQ_ENABLE=%h", en)) irq_mask = en[23:0];
    vseq                 = csi2rx_bringup_vseq::type_id::create("bringup");
    vseq.env             = env;
    vseq.lanes           = lanes;
    vseq.vc_exposure_map = vc_map;
    vseq.expected_width  = 16'(frame_w);
    vseq.expected_height = 16'(frame_h);
    vseq.fnum_check_en   = 1'b1;
    vseq.dma_on          = dma_on;
    vseq.irq_mask        = irq_mask;
    setup_vseq(vseq);
    env.ral.stream_config.axis_enable.set(axis_on);
    vseq.first_step = 1;
    vseq.last_step  = 13;
    vseq.start(null);
    fnum  = 16'd0;
    fnum1 = 16'd0;
  endtask

  // Settings of the bring-up of a derived test, after those above.
  protected virtual function void setup_vseq(csi2rx_bringup_vseq v);
  endfunction

  // ------------------------------------------------------------------------------------------
  // Packets
  // ------------------------------------------------------------------------------------------

  protected task send(csi2_pkt p, logic [3:0] err_sot = '0, logic [3:0] err_sync = '0,
                      logic [3:0] err_sot_hold = '0, logic [3:0] err_sync_data = '0,
                      realtime gap_ns = 1000.0);
    csi2_tx_pkt_seq seq = csi2_tx_pkt_seq::type_id::create("pkt_seq");
    seq.gap_ns        = gap_ns;
    seq.pkt           = p;
    seq.err_sot       = err_sot;
    seq.err_sync      = err_sync;
    seq.err_sot_hold  = err_sot_hold;
    seq.err_sync_data = err_sync_data;
    seq.start(env.csi2_tx.sqr);
  endtask

  protected task send_all(csi2_pkt q [$]);
    foreach (q[i]) send(q[i]);
  endtask

  // One frame of h lines with the next frame number. Line crc_line has a CRC error; line 0 is
  // short_bytes shorter.
  protected task frame(int unsigned h, int crc_line = -1, int unsigned short_bytes = 0);
    int unsigned wc = frame_w * 5 / 4;
    fnum++;
    send(csi2_short_pkt(2'd0, CSI2_DT_FS, fnum));
    for (int unsigned y = 0; y < h; y++) begin
      csi2_pkt p = csi2_long_pkt(2'd0, CSI2_DT_RAW10, rand_bytes(y == 0 ? wc - short_bytes : wc));
      if (int'(y) == crc_line) p.crc_xor = 16'h8000;
      send(p);
    end
    send(csi2_short_pkt(2'd0, CSI2_DT_FE, fnum));
  endtask

  // Line of w pixels, RAW10 or RAW12.
  protected function csi2_pkt line_pkt(logic [1:0] vc, logic [5:0] dt = CSI2_DT_RAW10,
                                       int unsigned w = 0);
    if (w == 0) w = frame_w;
    return csi2_long_pkt(vc, dt, rand_bytes(dt == CSI2_DT_RAW12 ? w * 3 / 2 : w * 5 / 4));
  endfunction

  // Frame Start, h lines and Frame End on channel vc, with the next frame number of vc.
  protected function void frame_pkts(output csi2_pkt q [$], input logic [1:0] vc,
                                     int unsigned h = 0, logic [5:0] dt = CSI2_DT_RAW10);
    logic [15:0] n;
    if (h == 0) h = frame_h;
    if (vc == 2'd1) n = ++fnum1;
    else n = ++fnum;
    q = {};
    q.push_back(csi2_short_pkt(vc, CSI2_DT_FS, n));
    repeat (h) q.push_back(line_pkt(vc, dt));
    q.push_back(csi2_short_pkt(vc, CSI2_DT_FE, n));
  endfunction

  // Staggered HDR capture: the lead frame starts, its first lag_after lines follow, then the
  // lag frame starts and the lines of the two channels alternate. Frame End of the lead
  // channel comes before the last lag lines.
  protected function void hdr_pkts(output csi2_pkt q [$], input bit lead, int unsigned h = 0,
                                   int unsigned lag_after = 1);
    csi2_pkt a [$], b [$];
    if (h == 0) h = frame_h;
    frame_pkts(a, {1'b0, lead}, h);
    frame_pkts(b, {1'b0, !lead}, h);
    q = {};
    for (int unsigned k = 0; k <= lag_after; k++) q.push_back(a.pop_front());
    while (a.size() != 0 || b.size() != 0) begin
      if (b.size() != 0) q.push_back(b.pop_front());
      if (a.size() != 0) q.push_back(a.pop_front());
    end
  endfunction

  protected function csi2_pkt null_pkt(int unsigned n);
    return csi2_long_pkt(2'd0, 6'h10, rand_bytes(n));
  endfunction

  protected function csi2_byte_q_t rand_bytes(int unsigned n);
    csi2_byte_q_t q;
    repeat (n) q.push_back(8'($urandom()));
    return q;
  endfunction

  protected task clock(bit hs);
    csi2_tx_clock_seq seq = csi2_tx_clock_seq::type_id::create("clock_seq");
    seq.hs = hs;
    seq.start(env.csi2_tx.sqr);
    #(1000.0);
  endtask

  // Trailing bytes of the PPI driver; a negative value restores the PHY model range.
  protected function void trailer(int lo, int hi = -2);
    cfg.tx.trailer_min = lo;
    cfg.tx.trailer_max = (hi == -2) ? lo : hi;
  endfunction

  // ------------------------------------------------------------------------------------------
  // Registers
  // ------------------------------------------------------------------------------------------

  protected task wr(uvm_reg rg, uvm_reg_data_t v);
    uvm_status_e st;
    rg.write(st, v);
    if (st != UVM_IS_OK) `uvm_error(get_type_name(), $sformatf("%s: write failed", rg.get_name()))
  endtask

  protected task rd(uvm_reg rg, output uvm_reg_data_t v);
    uvm_status_e st;
    rg.read(st, v);
    if (st != UVM_IS_OK) `uvm_error(get_type_name(), $sformatf("%s: read failed", rg.get_name()))
  endtask

  protected task expect_reg(uvm_reg rg, logic [31:0] exp, string when,
                            logic [31:0] mask = '1);
    uvm_reg_data_t v;
    rd(rg, v);
    if (((v[31:0] ^ exp) & mask) != '0)
      fail($sformatf("%s 0x%08h %s, expected 0x%08h", rg.get_name(), v, when, exp & mask));
  endtask

  // IRQ_STATUS after the packets of a case: every bit of req set, every bit of forbid clear.
  // The flags read are then cleared.
  protected task flags(logic [23:0] req, logic [23:0] forbid, string what);
    uvm_reg_data_t v;
    #(3000.0);
    rd(env.ral.irq_status, v);
    if ((v[23:0] & req) != req)
      fail($sformatf("%s: IRQ_STATUS 0x%06h, flags 0x%06h expected", what, v[23:0], req));
    if ((v[23:0] & forbid) != '0)
      fail($sformatf("%s: IRQ_STATUS 0x%06h, flags 0x%06h not expected", what, v[23:0],
                     v[23:0] & forbid));
    if (v[23:0] != '0) wr(env.ral.irq_status, v);
  endtask

  protected task soft_reset(bit v);
    env.ral.core_config.soft_reset.set(v);
    env.ral.core_config.full_reset.set(0);
    wr(env.ral.core_config, env.ral.core_config.get());
  endtask

  protected task soft_reset_pulse();
    soft_reset(1'b1);
    #(500.0);
    soft_reset(1'b0);
    #(2000.0);
  endtask

  protected task core_enable(bit v);
    env.ral.core_config.core_enable.set(v);
    env.ral.core_config.soft_reset.set(0);
    env.ral.core_config.full_reset.set(0);
    wr(env.ral.core_config, env.ral.core_config.get());
  endtask

  // Reads GENERIC_SHORT_PACKET until it returns 0; reg_sb compares each entry.
  protected task drain_gsp();
    uvm_reg_data_t v;
    repeat (env.cfg.dut.sp_fifo_depth + 1) begin
      rd(env.ral.generic_short_packet, v);
      if (v == 0) return;
    end
    fail("GENERIC_SHORT_PACKET not empty after FIFO depth reads");
  endtask

  // active_lanes, written with the burst FSM idle; applied once rxbyteclkhs runs.
  protected task write_lanes(int unsigned code);
    env.ral.protocol_config.active_lanes.set(code);
    wr(env.ral.protocol_config, env.ral.protocol_config.get());
  endtask

  protected task wait_applied(int unsigned code);
    uvm_reg_data_t v;
    realtime       t0 = $realtime;
    do begin
      rd(env.ral.protocol_config, v);
      if (v[11:10] == 2'(code)) return;
      #(200.0);
    end while ($realtime - t0 < 10_000.0);
    fail($sformatf("active_lanes_applied %0d 10 us after rxbyteclkhs started, expected %0d",
                   v[11:10], code));
  endtask

  protected function logic [31:0] stop_bits(logic [3:0] lanes_on);
    logic [31:0] v = '0;
    for (int x = 0; x < 4; x++) v[8 * x] = lanes_on[x];
    return v;
  endfunction

  protected function void fail(string msg);
    n_fail++;
    `uvm_error(get_type_name(), msg)
  endfunction

endclass
