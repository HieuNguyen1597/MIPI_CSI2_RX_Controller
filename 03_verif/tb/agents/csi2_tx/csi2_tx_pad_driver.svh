// File        : csi2_tx_pad_driver.svh
// Description : Drives phy_pad_if. Every pad pair is one control {drv[1:0], n, p}; all lanes
//               start in LP-11.
//               Clock lane HS entry: LP-01 (T_LPX), LP-00 (T_CLK-PREPARE), HS-0 (T_CLK-ZERO), then
//               a DDR clock with one UI per level; the item ends T_CLK-PRE after the first edge.
//               Exit: the clock ends on HS-0, held for T_CLK-TRAIL, then LP-11 for T_HS-EXIT.
//               Packet: one HS burst on lanes 0 to lanes-1, the bytes split by csi2_lane_split.
//               LP-01 (T_LPX), LP-00 (T_HS-PREPARE), HS-0 (T_HS-ZERO), the sync byte, the bytes
//               LSB first, then the inverse of the last bit (T_HS-TRAIL); a lane with fewer bytes
//               keeps its trail until the longest lane ends. Data bits change half a UI after the
//               clock edges. Then LP-11 for T_HS-EXIT and gap_ns.

class csi2_tx_pad_driver extends uvm_driver #(csi2_tx_item);

  `uvm_component_utils(csi2_tx_pad_driver)

  // Leader of a data burst: sync sequence 00011101, sent LSB first.
  localparam logic [7:0] SYNC_BYTE = 8'hB8;

  virtual phy_pad_if                 vif;
  csi2_tx_cfg                        cfg;
  uvm_analysis_port #(csi2_tx_burst) ap;
  realtime                           ui;
  realtime                           clk_t0;     // first clock edge: bit timing of the data lanes
  bit                                clk_hs;
  int unsigned                       n_bursts;
  local bit                          stop_req;

  function new(string name, uvm_component parent);
    super.new(name, parent);
  endfunction

  function void build_phase(uvm_phase phase);
    super.build_phase(phase);
    ap = new("ap", this);
  endfunction

  task run_phase(uvm_phase phase);
    ui = cfg.ui_ns();
    forever begin
      seq_item_port.get_next_item(req);
      `uvm_info("CSI2_TX", req.convert2string(), UVM_HIGH)
      case (req.kind)
        CSI2_TX_CLK_HS: if (!clk_hs) clock_hs();
        CSI2_TX_CLK_LP: if (clk_hs) clock_lp();
        default:        send_packet(req);
      endcase
      seq_item_port.item_done();
    end
  endtask

  local function void set_clk(logic [1:0] drv, logic p, logic n);
    vif.clk_pad = {drv, n, p};
  endfunction

  local task clock_hs();
    set_clk(PAD_DRV_LP, 1'b0, 1'b1);
    #(cfg.t_lpx);
    set_clk(PAD_DRV_LP, 1'b0, 1'b0);
    #(cfg.t_clk_prepare);
    set_clk(PAD_DRV_HS, 1'b0, 1'b1);
    #(cfg.t_clk_zero);
    clk_t0   = $realtime;
    clk_hs   = 1'b1;
    stop_req = 1'b0;
    fork
      run_clock();
    join_none
    #(cfg.t_clk_pre);
  endtask

  local task run_clock();
    bit level = 1'b1;
    while (!(stop_req && !level)) begin
      set_clk(PAD_DRV_HS, level, !level);
      #(ui);
      level = !level;
    end
    set_clk(PAD_DRV_HS, 1'b0, 1'b1);
    #(cfg.t_clk_trail);
    set_clk(PAD_DRV_LP, 1'b1, 1'b1);
    #(cfg.t_hs_exit);
    clk_hs = 1'b0;
  endtask

  local task clock_lp();
    stop_req = 1'b1;
    wait (!clk_hs);
  endtask

  // ------------------------------------------------------------------------------------------
  // Data lanes
  // ------------------------------------------------------------------------------------------

  local function logic [3:0] lane_mask();
    return 4'((1 << cfg.lanes) - 1);
  endfunction

  // Same LP state on the lanes in use; the others stay in LP-11.
  local function void set_data_lp(logic p, logic n);
    logic [15:0] v;
    logic [3:0]  m = lane_mask();
    for (int x = 0; x < 4; x++)
      v[4 * x +: 4] = m[x] ? {PAD_DRV_LP, n, p} : {PAD_DRV_LP, 1'b1, 1'b1};
    vif.dat_pad = v;
  endfunction

  // Waits for the next data bit boundary, half a UI after a clock edge.
  local task align_to_bit();
    realtime t    = $realtime - clk_t0;
    realtime half = ui / 2.0;
    realtime next = (t <= half) ? half : $ceil((t - half) / ui) * ui + half;
    #(next - t);
  endtask

  local task send_packet(csi2_tx_item it);
    csi2_tx_burst b;
    if (!clk_hs) begin
      `uvm_error("CSI2_TX", {"packet with the clock lane not in HS mode: ", it.convert2string()})
      return;
    end
    if ((it.err_sot | it.err_sot_hold | it.err_sync | it.err_sync_data) != '0)
      `uvm_error("CSI2_TX", {"SoT errors are not generated in PHY mode: ", it.convert2string()})
    b       = csi2_tx_burst::type_id::create("burst");
    b.idx   = n_bursts++;
    b.lanes = cfg.lanes;
    b.pkt   = it.pkt;
    csi2_lane_split(it.pkt.get_bytes(), cfg.lanes, b.lane_bytes);
    b.t_start      = $realtime;
    b.t_end        = b.t_start + cfg.burst_ns(b.lane_bytes[0].size());
    b.err_sot      = it.err_sot & lane_mask();
    b.err_sot_hold = it.err_sot_hold & lane_mask();
    b.err_sync     = it.err_sync & lane_mask();
    b.err_sync_data = it.err_sync_data & b.err_sync;
    cfg.trailer_range(b.trail_lo, b.trail_hi);
    b.trail_hi++;   // the PHY model gives up to one byte more in the system
    ap.write(b);
    hs_burst(b.lane_bytes);
    #(it.gap_ns);
  endtask

  local task hs_burst(csi2_byte_q_t lane_bytes [4]);
    bit          seq [4][$];
    int unsigned n_zero  = int'($floor(cfg.t_hs_zero / ui)) + 1;
    int unsigned n_trail = int'($floor(cfg.t_hs_trail / ui)) + 1;
    int unsigned len     = 0;
    logic [15:0] v;
    for (int x = 0; x < cfg.lanes; x++) begin
      repeat (n_zero) seq[x].push_back(1'b0);
      for (int k = 0; k < 8; k++) seq[x].push_back(SYNC_BYTE[k]);
      for (int i = 0; i < lane_bytes[x].size(); i++)
        for (int k = 0; k < 8; k++) seq[x].push_back(lane_bytes[x][i][k]);
      if (seq[x].size() > len) len = seq[x].size();
    end
    len += n_trail;
    for (int x = 0; x < cfg.lanes; x++) begin
      bit last = seq[x][$];
      while (seq[x].size() < len) seq[x].push_back(!last);
    end

    set_data_lp(1'b0, 1'b1);
    #(cfg.t_lpx);
    set_data_lp(1'b0, 1'b0);
    #(cfg.t_hs_prepare + 5.0 * ui);
    align_to_bit();
    v = vif.dat_pad;
    for (int i = 0; i < len; i++) begin
      for (int x = 0; x < cfg.lanes; x++) v[4 * x +: 4] = {PAD_DRV_HS, !seq[x][i], seq[x][i]};
      vif.dat_pad = v;
      #(ui);
    end
    set_data_lp(1'b1, 1'b1);
    #(cfg.t_hs_exit);
  endtask

endclass
