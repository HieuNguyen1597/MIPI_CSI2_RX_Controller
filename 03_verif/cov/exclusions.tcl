# File        : exclusions.tcl
# Description : Code coverage exclusions of the MAX_LANES = 2 build, applied after the merge of
#               the coverage databases. Each entry gives its reason. Block and expression numbers
#               are those of the merged coverage model.

# ------------------------------------------------------------------------------------------
# Blocks and expressions that cannot be reached
# ------------------------------------------------------------------------------------------

# Test Pattern Generator: ST_CALC_THRESHOLDS held for a second cycle.
exclude -inst m_fpt_csi2rx_wrap.u_csi2rx_core_0.u_tpg_0 -block 8 \
  -comment "CALC_THRESHOLDS lasts one cycle: w_calc_done is always 1 in that state"

# Packet Analyzer: default branch of f_ecc_code.
exclude -inst m_fpt_csi2rx_wrap.u_csi2rx_core_0.u_packet_analyzer_0 -block 26 \
  -comment "f_ecc_code default: the function is called only for header bits 0 to 23"

# CSR & AXI4-Lite Subordinate: default branch of f_hs_ofs.
exclude -inst m_fpt_csi2rx_wrap.u_csi2rx_core_0.u_csr_axi4lite_0 -block 19 \
  -comment "f_hs_ofs default: the function is called only with the handshake indices it lists"

# DMA: record word counter at its maximum.
exclude -inst m_fpt_csi2rx_wrap.u_csi2rx_core_0.u_dma_0 -block 149 \
  -comment "a metadata record has fewer than 15 words: reg_ra_cnt never reaches 4'hF"

# AXI4-Stream Master: skip_arm of capture slot 1.
exclude -inst m_fpt_csi2rx_wrap.u_csi2rx_core_0.u_axi4_stream_0 -block 25 \
  -comment "i_asm_skip_mask is the constant 2'b01 from Control FSM: bit 1 is never set"
exclude -inst m_fpt_csi2rx_wrap.u_csi2rx_core_0.u_axi4_stream_0 -expression 2.1 4.1 \
  -comment "i_asm_skip_mask is the constant 2'b01 from Control FSM"

# ------------------------------------------------------------------------------------------
# Not exercised by the testbench
# ------------------------------------------------------------------------------------------

# DMA: expected line count of a Test Pattern Generator frame written to memory. The testbench
# does not model TPG frames written by the DMA.
exclude -inst m_fpt_csi2rx_wrap.u_csi2rx_core_0.u_dma_0 -block 214 \
  -comment "testbench limit: TPG frames written by the DMA are not modelled"
exclude -inst m_fpt_csi2rx_wrap.u_csi2rx_core_0.u_dma_0.gen_buf\[0\] -block 4 \
  -comment "testbench limit: TPG frames written by the DMA are not modelled"
exclude -inst m_fpt_csi2rx_wrap.u_csi2rx_core_0.u_dma_0.gen_buf\[0\] -expression 1.1 \
  -comment "testbench limit: TPG frames written by the DMA are not modelled"
exclude -inst m_fpt_csi2rx_wrap.u_csi2rx_core_0.u_dma_0.gen_buf\[1\] -block 4 \
  -comment "testbench limit: TPG frames written by the DMA are not modelled"
exclude -inst m_fpt_csi2rx_wrap.u_csi2rx_core_0.u_dma_0.gen_buf\[1\] -expression 1.1 \
  -comment "testbench limit: TPG frames written by the DMA are not modelled"

# ------------------------------------------------------------------------------------------
# Toggle: AXI fields that are constant
# ------------------------------------------------------------------------------------------

exclude -inst m_fpt_csi2rx_wrap -toggle o_csi2rx_axi_awsize o_csi2rx_axi_awburst \
    o_csi2rx_axi_awlock o_csi2rx_axi_awcache o_csi2rx_axi_bready \
  -comment "constant: AWSIZE is the bus width, INCR bursts, AWCACHE 4'b0011, BREADY 1"
exclude -inst m_fpt_csi2rx_wrap -toggle o_csi2rx_axi_awid\[2-3\] i_csi2rx_axi_bid\[2-3\] \
  -comment "the DMA sets AWID bits 1:0 only (stream, buffer); the upper bits are 0"
exclude -inst m_fpt_csi2rx_wrap -toggle o_csi2rx_axis_tid\[1\] \
  -comment "TID is the capture slot, VC0 or VC1: bit 1 is always 0"

exclude -inst m_fpt_csi2rx_wrap.u_csi2rx_core_0 -toggle o_m_axi4_awsize o_m_axi4_awburst \
    o_m_axi4_awlock o_m_axi4_awcache o_m_axi4_bready \
  -comment "constant: AWSIZE is the bus width, INCR bursts, AWCACHE 4'b0011, BREADY 1"
exclude -inst m_fpt_csi2rx_wrap.u_csi2rx_core_0 -toggle o_m_axi4_awid\[2-3\] \
    i_m_axi4_bid\[2-3\] \
  -comment "the DMA sets AWID bits 1:0 only (stream, buffer); the upper bits are 0"
exclude -inst m_fpt_csi2rx_wrap.u_csi2rx_core_0 -toggle o_m_axis_tid\[1\] \
  -comment "TID is the capture slot, VC0 or VC1: bit 1 is always 0"

# ------------------------------------------------------------------------------------------
# Toggle: lanes 2 and 3, escape mode
# ------------------------------------------------------------------------------------------

exclude -inst m_fpt_csi2rx_wrap -toggle i_csi2rx_ulpsactivenot_2 i_csi2rx_rxdatahs_2 \
    i_csi2rx_rxvalidhs_2 i_csi2rx_rxactivehs_2 i_csi2rx_rxsynchs_2 i_csi2rx_rxskewcalhs_2 \
    i_csi2rx_errsoths_2 i_csi2rx_errsotsynchs_2 i_csi2rx_ulpsactivenot_3 i_csi2rx_rxdatahs_3 \
    i_csi2rx_rxvalidhs_3 i_csi2rx_rxactivehs_3 i_csi2rx_rxsynchs_3 i_csi2rx_rxskewcalhs_3 \
    i_csi2rx_errsoths_3 i_csi2rx_errsotsynchs_3 o_csi2rx_dl_enable_2 o_csi2rx_forcerxmode_2 \
    o_csi2rx_dl_enable_3 o_csi2rx_forcerxmode_3 \
  -comment "MAX_LANES = 2: lanes 2 and 3 are not used"

exclude -inst m_fpt_csi2rx_wrap.u_csi2rx_core_0 -toggle i_ulpsactivenot_2 i_rxdatahs_2 \
    i_rxvalidhs_2 i_rxactivehs_2 i_rxsynchs_2 i_rxskewcalhs_2 i_errsoths_2 i_errsotsynchs_2 \
    i_ulpsactivenot_3 i_rxdatahs_3 i_rxvalidhs_3 i_rxactivehs_3 i_rxsynchs_3 i_rxskewcalhs_3 \
    i_errsoths_3 i_errsotsynchs_3 o_dl_enable_2 o_forcerxmode_2 o_dl_enable_3 o_forcerxmode_3 \
    w_b01_stopstate_2 w_b01_rxdatahs_2 w_b01_rxvalidhs_2 w_b01_rxactivehs_2 w_b01_rxsynchs_2 \
    w_b01_rxskewcalhs_2 w_b01_errsoths_2 w_b01_errsotsynchs_2 w_b01_dl_enable_2 \
    w_b01_forcerxmode_2 w_b01_stopstate_3 w_b01_rxdatahs_3 w_b01_rxvalidhs_3 \
    w_b01_rxactivehs_3 w_b01_rxsynchs_3 w_b01_rxskewcalhs_3 w_b01_errsoths_3 \
    w_b01_errsotsynchs_3 w_b01_dl_enable_3 w_b01_forcerxmode_3 \
  -comment "MAX_LANES = 2: lanes 2 and 3 are not used"

exclude -inst m_fpt_csi2rx_wrap.u_csi2rx_core_0.u_ppi_0 -toggle i_ulpsactivenot_2 i_rxdatahs_2 \
    i_rxvalidhs_2 i_rxactivehs_2 i_rxsynchs_2 i_rxskewcalhs_2 i_errsoths_2 i_errsotsynchs_2 \
    i_ulpsactivenot_3 i_rxdatahs_3 i_rxvalidhs_3 i_rxactivehs_3 i_rxsynchs_3 i_rxskewcalhs_3 \
    i_errsoths_3 i_errsotsynchs_3 o_dl_enable_2 o_forcerxmode_2 o_dl_enable_3 o_forcerxmode_3 \
    i_dl_enable_2 i_forcerxmode_2 i_dl_enable_3 i_forcerxmode_3 \
    o_stopstate_2 o_rxdatahs_2 o_rxvalidhs_2 o_rxactivehs_2 o_rxsynchs_2 o_rxskewcalhs_2 \
    o_errsoths_2 o_errsotsynchs_2 o_stopstate_3 o_rxdatahs_3 o_rxvalidhs_3 o_rxactivehs_3 \
    o_rxsynchs_3 o_rxskewcalhs_3 o_errsoths_3 o_errsotsynchs_3 w_dl_enable_2 w_forcerxmode_2 \
    w_stopstate_2 w_rxdatahs_2 w_rxvalidhs_2 w_rxactivehs_2 w_rxsynchs_2 w_rxskewcalhs_2 \
    w_errsoths_2 w_errsotsynchs_2 w_dl_enable_3 w_forcerxmode_3 w_stopstate_3 w_rxdatahs_3 \
    w_rxvalidhs_3 w_rxactivehs_3 w_rxsynchs_3 w_rxskewcalhs_3 w_errsoths_3 w_errsotsynchs_3 \
  -comment "MAX_LANES = 2: lanes 2 and 3 are not used"

exclude -inst m_fpt_csi2rx_wrap.u_csi2rx_core_0.u_lane_management_0 -toggle i_rxdatahs_2 \
    i_rxvalidhs_2 i_rxactivehs_2 i_rxsynchs_2 i_rxskewcalhs_2 i_errsoths_2 i_errsotsynchs_2 \
    i_rxdatahs_3 i_rxvalidhs_3 i_rxactivehs_3 i_rxsynchs_3 i_rxskewcalhs_3 i_errsoths_3 \
    i_errsotsynchs_3 \
  -comment "MAX_LANES = 2: lanes 2 and 3 are not used"

exclude -inst m_fpt_csi2rx_wrap -toggle i_csi2rx_rxclkesc_2 i_csi2rx_rxlpdtesc_2 \
    i_csi2rx_rxulpsesc_2 i_csi2rx_rxtriggeresc_2 i_csi2rx_rxdataesc_2 i_csi2rx_rxvalidesc_2 \
    i_csi2rx_erresc_2 i_csi2rx_errsyncesc_2 i_csi2rx_errcontrol_2 i_csi2rx_rxclkesc_3 \
    i_csi2rx_rxlpdtesc_3 i_csi2rx_rxulpsesc_3 i_csi2rx_rxtriggeresc_3 i_csi2rx_rxdataesc_3 \
    i_csi2rx_rxvalidesc_3 i_csi2rx_erresc_3 i_csi2rx_errsyncesc_3 i_csi2rx_errcontrol_3 \
  -comment "MAX_LANES = 2: lanes 2 and 3 are not used"
exclude -inst m_fpt_csi2rx_wrap -toggle i_csi2rx_rxtriggeresc_1\[3\] i_csi2rx_rxdataesc_1\[0\] \
  -comment "escape mode inputs are not used by the controller; the random values missed these bits"

exclude -inst m_fpt_csi2rx_wrap.u_csi2rx_core_0 -toggle i_rxclkesc_2 i_rxlpdtesc_2 \
    i_rxulpsesc_2 i_rxtriggeresc_2 i_rxdataesc_2 i_rxvalidesc_2 i_erresc_2 i_errsyncesc_2 \
    i_errcontrol_2 i_rxclkesc_3 i_rxlpdtesc_3 i_rxulpsesc_3 i_rxtriggeresc_3 i_rxdataesc_3 \
    i_rxvalidesc_3 i_erresc_3 i_errsyncesc_3 i_errcontrol_3 \
  -comment "MAX_LANES = 2: lanes 2 and 3 are not used"
exclude -inst m_fpt_csi2rx_wrap.u_csi2rx_core_0 -toggle i_rxtriggeresc_1\[3\] i_rxdataesc_1\[0\] \
  -comment "escape mode inputs are not used by the controller; the random values missed these bits"

exclude -inst m_fpt_csi2rx_wrap.u_csi2rx_core_0.u_ppi_0 -toggle i_rxclkesc_2 i_rxlpdtesc_2 \
    i_rxulpsesc_2 i_rxtriggeresc_2 i_rxdataesc_2 i_rxvalidesc_2 i_erresc_2 i_errsyncesc_2 \
    i_errcontrol_2 i_rxclkesc_3 i_rxlpdtesc_3 i_rxulpsesc_3 i_rxtriggeresc_3 i_rxdataesc_3 \
    i_rxvalidesc_3 i_erresc_3 i_errsyncesc_3 i_errcontrol_3 \
  -comment "MAX_LANES = 2: lanes 2 and 3 are not used"
exclude -inst m_fpt_csi2rx_wrap.u_csi2rx_core_0.u_ppi_0 -toggle i_rxtriggeresc_1\[3\] \
    i_rxdataesc_1\[0\] \
  -comment "escape mode inputs are not used by the controller; the random values missed these bits"
