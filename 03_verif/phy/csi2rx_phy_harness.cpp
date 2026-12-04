// File        : csi2rx_phy_harness.cpp
// Description : Port binding and pad drive of the mipirxphy wrapper (see csi2rx_phy_harness.h).

#include "csi2rx_phy_harness.h"

#include <string>

namespace {

// Drive kind on a pad pair, from the 2-bit control. Anything that is not 0, 1 or 2 releases the pads.
int drive_strength(const sc_dt::sc_lv<2>& drv) {
    if (!drv.is_01()) return vl::ST_HIGHZ;
    switch (drv.to_uint()) {
        case 1: return vl::ST_PULL;
        case 2: return vl::ST_STRONG;
        default: return vl::ST_HIGHZ;
    }
}

void drive_pad(vl::sres& pad, const sc_dt::sc_logic& v, int st) {
    if (st == vl::ST_HIGHZ)
        pad.write_s(sc_dt::SC_LOGIC_Z, vl::ST_HIGHZ);
    else
        pad.write_s(v, st);
}

}  // namespace

csi2rx_phy_harness::csi2rx_phy_harness(sc_core::sc_module_name nm) : sc_core::sc_module(nm) {
    // The model uses timescales down to 1 fs; a coarser resolution would round its delays.
    if (sc_core::sc_get_time_resolution().to_seconds() > 1.5e-15) {
        const std::string msg = "time resolution is " + sc_core::sc_get_time_resolution().to_string() +
                                "; the PHY model needs 1 fs";
        SC_REPORT_ERROR("csi2rx_phy_harness", msg.c_str());
    }
    phy.reset(new mipirxphy("u_mipirxphy"));
    mipirxphy& p = *phy;
    int k1 = 0;  // next free 1-bit sink

    // ---- pads, supplies, analog lines
    p.MIPIRX_CLKP(pad_clkp_);
    p.MIPIRX_CLKN(pad_clkn_);
    p.MIPIRX_DAT0P(pad_dat0p_);
    p.MIPIRX_DAT0N(pad_dat0n_);
    p.MIPIRX_DAT1P(pad_dat1p_);
    p.MIPIRX_DAT1N(pad_dat1n_);
    p.MIPIRX_DAT2P(pad_dat2p_);
    p.MIPIRX_DAT2N(pad_dat2n_);
    p.MIPIRX_DAT3P(pad_dat3p_);
    p.MIPIRX_DAT3N(pad_dat3n_);
    p.MIPIRX_VDD(vdd_);
    p.MIPIRX_VSS(vss_);
    p.MIPIRX_AGND(agnd_);
    p.MIPIRX_VP(tie1_);
    p.MIPIRX_VPH(tie1_);
    p.MIPIRX_VPL(tie1_);
    p.MIPIRX_PLL_VBG(tie1_);
    p.MIPIRX_REXT(tie0_);
    p.MIPIRX_ATB(atb_);
    p.MIPIRX_RX_ATB_LINE(rx_atb_line_);
    p.MIPIRX_RX_HSDDR_CLK_M(hsddr_clk_m_);
    p.MIPIRX_RX_HSDDR_CLK_P(hsddr_clk_p_);
    p.MIPIRX_RX_OSC_CLK_M(osc_clk_m_);
    p.MIPIRX_RX_OSC_CLK_P(osc_clk_p_);
    p.MIPIRX_IO_ATB(tiez_);
    p.MIPIRX_PLL_IO_ATB(tiez_);
    p.MIPIRX_PLL_ATB_SENSE(tiez_);
    // pads of the PLL I/O ring, not lanes
    p.MIPIRX_DATAN0(tiez_);
    p.MIPIRX_DATAN1(tiez_);
    p.MIPIRX_DATAN2(tiez_);
    p.MIPIRX_DATAN3(tiez_);
    p.MIPIRX_DATAP0(tiez_);
    p.MIPIRX_DATAP1(tiez_);
    p.MIPIRX_DATAP2(tiez_);
    p.MIPIRX_DATAP3(tiez_);
    p.MIPIRX_VREG_MPLL(nc1_[k1++]);

    // ---- clocks, reset, lane control
    p.mipi_pclk(cfg_clk);
    p.mipi_clk(ref_clk);
    p.dphy_reset_n(rstz);
    p.mipi_reset_n(tie1_);
    p.sysc2mipirxphy_shutdownz(shutdownz);
    p.sysc2mipirxphy_enableclk(enableclk);
    p.mipirxphy_enable(enable);
    p.sysc2mipirxphy_forcerxmode_0(forcerxmode_b_[0]);
    p.sysc2mipirxphy_forcerxmode_1(forcerxmode_b_[1]);
    p.sysc2mipirxphy_forcerxmode_2(forcerxmode_b_[2]);
    p.sysc2mipirxphy_forcerxmode_3(forcerxmode_b_[3]);
    p.sysc2mipirxphy_hsfreqrange(hsfreqrange);
    p.sysc2mipirxphy_cfgclkfreqrange(cfgclkfreqrange);
    // lane 0 is a receiver; no turnaround
    p.sysc2mipirxphy_basedir(tie1_);
    p.sysc2mipirxphy_turndisable_0(tie0_);
    p.sysc2mipirxphy_turnrequest_0(tie0_);
    p.sysc2mipirxphy_forcetxstopmode_0(tie0_);
    p.mipirxphy2sysc_direction(nc1_[k1++]);
    p.mipirxphy2sysc_errcontentionlp0_0(nc1_[k1++]);
    p.mipirxphy2sysc_errcontentionlp1_0(nc1_[k1++]);

    // ---- test interface
    p.mipirx2phy_testclk(testclk);
    p.mipirx2phy_testclr(testclr);
    p.mipirx2phy_testen(testen);
    p.mipirx2phy_testdin(testdin);
    p.phy2mipirx_testdout(testdout);

    // ---- clock lane and common PPI
    p.rxbyteclkhs(rxbyteclkhs);
    p.rxclkactivehs(rxclkactivehs);
    p.rxulpsclknot(rxulpsclknot);
    p.stopstateclk(stopstateclk);
    p.rxskewcalhs(rxskewcalhs);

    // ---- data lane HS
    p.rxdatahs_0(rxdatahs_0);
    p.rxdatahs_1(rxdatahs_1);
    p.rxdatahs_2(rxdatahs_2);
    p.rxdatahs_3(rxdatahs_3);
    p.rxvalidhs_0(rxvalidhs_0);
    p.rxvalidhs_1(rxvalidhs_1);
    p.rxvalidhs_2(rxvalidhs_2);
    p.rxvalidhs_3(rxvalidhs_3);
    p.mipirxphy2sysc_rxactivehs_0(rxactivehs_0);
    p.mipirxphy2sysc_rxactivehs_1(rxactivehs_1);
    p.mipirxphy2sysc_rxactivehs_2(rxactivehs_2);
    p.mipirxphy2sysc_rxactivehs_3(rxactivehs_3);
    p.mipirxphy2sysc_rxsynchs_0(rxsynchs_0);
    p.mipirxphy2sysc_rxsynchs_1(rxsynchs_1);
    p.mipirxphy2sysc_rxsynchs_2(rxsynchs_2);
    p.mipirxphy2sysc_rxsynchs_3(rxsynchs_3);
    p.mipirxphy_errsoths_0(errsoths_0);
    p.mipirxphy_errsoths_1(errsoths_1);
    p.mipirxphy_errsoths_2(errsoths_2);
    p.mipirxphy_errsoths_3(errsoths_3);
    p.mipirxphy_errsotsynchs_0(errsotsynchs_0);
    p.mipirxphy_errsotsynchs_1(errsotsynchs_1);
    p.mipirxphy_errsotsynchs_2(errsotsynchs_2);
    p.mipirxphy_errsotsynchs_3(errsotsynchs_3);
    p.stopstatedata_0(stopstatedata_0);
    p.stopstatedata_1(stopstatedata_1);
    p.stopstatedata_2(stopstatedata_2);
    p.stopstatedata_3(stopstatedata_3);

    // ---- data lane escape mode
    p.rxclkesc_0(rxclkesc_0);
    p.rxclkesc_1(rxclkesc_1);
    p.rxclkesc_2(rxclkesc_2);
    p.rxclkesc_3(rxclkesc_3);
    p.rxdataesc_0(rxdataesc_0);
    p.rxdataesc_1(rxdataesc_1);
    p.rxdataesc_2(rxdataesc_2);
    p.rxdataesc_3(rxdataesc_3);
    p.mipirxphy2sysc_rxvalidesc_0(rxvalidesc_0);
    p.mipirxphy2sysc_rxvalidesc_1(rxvalidesc_1);
    p.mipirxphy2sysc_rxvalidesc_2(rxvalidesc_2);
    p.mipirxphy2sysc_rxvalidesc_3(rxvalidesc_3);
    p.mipirxphy2sysc_rxlpdtesc_0(rxlpdtesc_0);
    p.mipirxphy2sysc_rxlpdtesc_1(rxlpdtesc_1);
    p.mipirxphy2sysc_rxlpdtesc_2(rxlpdtesc_2);
    p.mipirxphy2sysc_rxlpdtesc_3(rxlpdtesc_3);
    p.rxulpsesc_0(rxulpsesc_0);
    p.rxulpsesc_1(rxulpsesc_1);
    p.rxulpsesc_2(rxulpsesc_2);
    p.rxulpsesc_3(rxulpsesc_3);
    p.mipirxphy2sysc_rxtriggeresc_0(rxtriggeresc_0);
    p.mipirxphy2sysc_rxtriggeresc_1(rxtriggeresc_1);
    p.mipirxphy2sysc_rxtriggeresc_2(rxtriggeresc_2);
    p.mipirxphy2sysc_rxtriggeresc_3(rxtriggeresc_3);
    p.mipirxphy_erresc_0(erresc_0);
    p.mipirxphy_erresc_1(erresc_1);
    p.mipirxphy_erresc_2(erresc_2);
    p.mipirxphy_erresc_3(erresc_3);
    p.mipirxphy2sysc_errsyncesc_0(errsyncesc_0);
    p.mipirxphy2sysc_errsyncesc_1(errsyncesc_1);
    p.mipirxphy2sysc_errsyncesc_2(errsyncesc_2);
    p.mipirxphy2sysc_errsyncesc_3(errsyncesc_3);
    p.mipirxphy2sysc_errcontrol_0(errcontrol_0);
    p.mipirxphy2sysc_errcontrol_1(errcontrol_1);
    p.mipirxphy2sysc_errcontrol_2(errcontrol_2);
    p.mipirxphy2sysc_errcontrol_3(errcontrol_3);

    // ---- BIST and continuity test: off
    p.mipirxphy_bisten(tie0_);
    p.mipirxphy_bistdone(nc1_[k1++]);
    p.mipirxphy_bistok(nc1_[k1++]);
    p.sysc2mipirxphy_cont_en(tie0_);
    p.MIPIRXPHY_CONT_DAT0_o(nc1_[k1++]);
    p.MIPIRXPHY_CONT_DAT0_oen(nc1_[k1++]);
    p.MIPIRXPHY_CONT_DAT1_o(nc1_[k1++]);
    p.MIPIRXPHY_CONT_DAT1_oen(nc1_[k1++]);
    p.MIPIRXPHY_CONT_DAT2_o(nc1_[k1++]);
    p.MIPIRXPHY_CONT_DAT2_oen(nc1_[k1++]);
    p.MIPIRXPHY_CONT_DAT3_o(nc1_[k1++]);
    p.MIPIRXPHY_CONT_DAT3_oen(nc1_[k1++]);
    p.MIPIRXPHY_CONT_DAT4_o(nc1_[k1++]);
    p.MIPIRXPHY_CONT_DAT4_oen(nc1_[k1++]);
    p.MIPIRXPHY_CONT_DAT5_o(nc1_[k1++]);
    p.MIPIRXPHY_CONT_DAT5_oen(nc1_[k1++]);
    p.MIPIRXPHY_CONT_DAT6_o(nc1_[k1++]);
    p.MIPIRXPHY_CONT_DAT6_oen(nc1_[k1++]);
    p.MIPIRXPHY_CONT_DAT7_o(nc1_[k1++]);
    p.MIPIRXPHY_CONT_DAT7_oen(nc1_[k1++]);
    p.MIPIRXPHY_CONT_DAT8_o(nc1_[k1++]);
    p.MIPIRXPHY_CONT_DAT8_oen(nc1_[k1++]);
    p.MIPIRXPHY_CONT_DAT9_o(nc1_[k1++]);
    p.MIPIRXPHY_CONT_DAT9_oen(nc1_[k1++]);
    p.MIPIRXPHY_CONT_DAT10_o(nc1_[k1++]);
    p.MIPIRXPHY_CONT_DAT10_oen(nc1_[k1++]);

    // ---- PLL: only used by BIST in this configuration; controls inactive
    p.sysc2mipirxphy_pll_m(tie0_w10_);
    p.sysc2mipirxphy_pll_n(tie0_w4_);
    p.sysc2mipirxphy_vco_cntrl(tie0_w6_);
    p.sysc2mipirxphy_prop_cntrl(tie0_w6_);
    p.sysc2mipirxphy_int_cntrl(tie0_w6_);
    p.sysc2mipirxphy_gmp_cntrl(tie0_w2_);
    p.sysc2mipirxphy_clksel(tie0_w2_);
    p.sysc2mipirxphy_force_lock(tie0_);
    p.sysc2mipirxphy_clkouten_left(tie0_);
    p.sysc2mipirxphy_clkouten_right(tie0_);
    p.sysc2mipirxphy_updatepll(tie0_);
    p.sysc2mipirxphy_shadow_clear(tie0_);
    p.sysc2mipirxphy_pll_shadow_control(tie0_);
    p.sysc2mipirxphy_pll_testlock(tie0_);
    p.pll_refclk(nc1_[k1++]);
    p.mipirxphy2sysc_lock_phy(nc1_[k1++]);
    p.mipirxphy2sysc_testlock(nc1_[k1++]);
    p.mipirxphy2sysc_pll_shadow_control_obs(nc1_[k1++]);
    p.mipirxphy2sysc_m_obs(nc10_[0]);
    p.mipirxphy2sysc_n_obs(nc4_[0]);
    p.mipirxphy2sysc_vco_cntrl_obs(nc6_[0]);
    p.mipirxphy2sysc_prop_cntrl_obs(nc6_[1]);
    p.mipirxphy2sysc_int_cntrl_obs(nc6_[2]);
    p.mipirxphy2sysc_gmp_cntrl_obs(nc2_[0]);
    p.mipirxphy2sysc_cpbias_cntrl_obs(nc7_[0]);

    // ---- scan: functional mode
    p.scan_mode(tie0_);
    p.scan_set_rst_n(tie1_);
    p.scan_shift(tie0_);
    p.scan_shift_cg(tie0_);
    p.scanclk(tie0_);
    p.scanen(tie0_);
    p.scanin(tie0_);
    p.scanluctrl(tie0_);
    p.scanout(nc1_[k1++]);
    p.scan_cfgclk_in(tie0_w17_);
    p.scan_cfgclk_luctrl(tie0_w17_);
    p.scan_cfgclk_out(nc17_[0]);
    p.scan_testclk_in(tie0_w16_);
    p.scan_testclk_luctrl(tie0_w16_);
    p.scan_testclk_out(nc16_[0]);
    p.scan_lsrx0_clk(tie0_);
    p.scan_lsrx0_in(tie0_);
    p.scan_lsrx0_luctrl(tie0_);
    p.scan_lsrx0_out(nc1_[k1++]);
    p.scan_lsrx1_clk(tie0_);
    p.scan_lsrx1_in(tie0_);
    p.scan_lsrx1_luctrl(tie0_);
    p.scan_lsrx1_out(nc1_[k1++]);
    p.scan_lsrx2_clk(tie0_);
    p.scan_lsrx2_in(tie0_);
    p.scan_lsrx2_luctrl(tie0_);
    p.scan_lsrx2_out(nc1_[k1++]);
    p.scan_lsrx3_clk(tie0_);
    p.scan_lsrx3_in(tie0_);
    p.scan_lsrx3_luctrl(tie0_);
    p.scan_lsrx3_out(nc1_[k1++]);
    p.scan_lsrxclk_clk(tie0_);
    p.scan_lsrxclk_in(tie0_);
    p.scan_lsrxclk_luctrl(tie0_);
    p.scan_lsrxclk_out(nc1_[k1++]);
    p.scan_rx0_rxhs_ddl_tune_clk(tie0_);
    p.scan_rx0_rxhs_ddl_tune_in(tie0_);
    p.scan_rx0_rxhs_ddl_tune_luctrl(tie0_);
    p.scan_rx0_rxhs_ddl_tune_out(nc1_[k1++]);
    p.scan_rx1_rxhs_ddl_tune_clk(tie0_);
    p.scan_rx1_rxhs_ddl_tune_in(tie0_);
    p.scan_rx1_rxhs_ddl_tune_luctrl(tie0_);
    p.scan_rx1_rxhs_ddl_tune_out(nc1_[k1++]);
    p.scan_rx2_rxhs_ddl_tune_clk(tie0_);
    p.scan_rx2_rxhs_ddl_tune_in(tie0_);
    p.scan_rx2_rxhs_ddl_tune_luctrl(tie0_);
    p.scan_rx2_rxhs_ddl_tune_out(nc1_[k1++]);
    p.scan_rx3_rxhs_ddl_tune_clk(tie0_);
    p.scan_rx3_rxhs_ddl_tune_in(tie0_);
    p.scan_rx3_rxhs_ddl_tune_luctrl(tie0_);
    p.scan_rx3_rxhs_ddl_tune_out(nc1_[k1++]);
    p.scan_rx0_rxhs_word_clk(tie0_);
    p.scan_rx1_rxhs_word_clk(tie0_);
    p.scan_rx2_rxhs_word_clk(tie0_);
    p.scan_rx3_rxhs_word_clk(tie0_);
    p.scan_rx0_rxhs_word_if_clk(tie0_);
    p.scan_rx0_rxhs_word_if_in(tie0_);
    p.scan_rx0_rxhs_word_if_luctrl(tie0_);
    p.scan_rx0_rxhs_word_if_out(nc1_[k1++]);
    p.scan_rx1_rxhs_word_if_clk(tie0_);
    p.scan_rx1_rxhs_word_if_in(tie0_);
    p.scan_rx1_rxhs_word_if_luctrl(tie0_);
    p.scan_rx1_rxhs_word_if_out(nc1_[k1++]);
    p.scan_rx2_rxhs_word_if_clk(tie0_);
    p.scan_rx2_rxhs_word_if_in(tie0_);
    p.scan_rx2_rxhs_word_if_luctrl(tie0_);
    p.scan_rx2_rxhs_word_if_out(nc1_[k1++]);
    p.scan_rx3_rxhs_word_if_clk(tie0_);
    p.scan_rx3_rxhs_word_if_in(tie0_);
    p.scan_rx3_rxhs_word_if_luctrl(tie0_);
    p.scan_rx3_rxhs_word_if_out(nc1_[k1++]);
    p.scan_rx0_rxhs_word_in(tie0_w10_);
    p.scan_rx0_rxhs_word_luctrl(tie0_w10_);
    p.scan_rx0_rxhs_word_out(nc10_[1]);
    p.scan_rx1_rxhs_word_in(tie0_w3_);
    p.scan_rx1_rxhs_word_luctrl(tie0_w3_);
    p.scan_rx1_rxhs_word_out(nc3_[0]);
    p.scan_rx2_rxhs_word_in(tie0_w3_);
    p.scan_rx2_rxhs_word_luctrl(tie0_w3_);
    p.scan_rx2_rxhs_word_out(nc3_[1]);
    p.scan_rx3_rxhs_word_in(tie0_w3_);
    p.scan_rx3_rxhs_word_luctrl(tie0_w3_);
    p.scan_rx3_rxhs_word_out(nc3_[2]);
    p.scan_rxclk_lb_word_clk(tie0_);
    p.scan_rxclk_lb_word_in(tie0_);
    p.scan_rxclk_lb_word_luctrl(tie0_);
    p.scan_rxclk_lb_word_out(nc1_[k1++]);
    p.scan_rxclk_rxhs_osc_out_if_clk(tie0_);
    p.scan_rxclk_rxhs_osc_out_if_in(tie0_);
    p.scan_rxclk_rxhs_osc_out_if_luctrl(tie0_);
    p.scan_rxclk_rxhs_osc_out_if_out(nc1_[k1++]);

    sc_assert(k1 == static_cast<int>(nc1_.size()));

    // ---- processes
    SC_METHOD(drive_supplies);

    SC_METHOD(drive_pads);
    sensitive << clk_pad << dat_pad;

    SC_METHOD(split_forcerxmode);
    sensitive << forcerxmode;

    SC_METHOD(copy_internal_flags);
    sensitive << p.nc_u_mipi_4_rx_dphy_ns_ulpsactivenotclk << p.nc_u_mipi_4_rx_dphy_ns_ulpsactivenot_0
              << p.nc_u_mipi_4_rx_dphy_ns_ulpsactivenot_1 << p.nc_u_mipi_4_rx_dphy_ns_ulpsactivenot_2
              << p.nc_u_mipi_4_rx_dphy_ns_ulpsactivenot_3 << p.u_mipi_4_rx_dphy_ns->mipi_if_inst->state_main;
}

// Supplies are driven once, so that they stay valid whatever the model writes on its inout supply pins.
void csi2rx_phy_harness::drive_supplies() {
    vdd_.write(sc_dt::SC_LOGIC_1);
    vss_.write(sc_dt::SC_LOGIC_0);
    agnd_.write(sc_dt::SC_LOGIC_0);
}

// Pad pairs follow their controls: LP levels at pull strength, HS levels at strong strength.
void csi2rx_phy_harness::drive_pads() {
    const sc_dt::sc_lv<4> c = clk_pad.read();
    const int st_clk = drive_strength(c.range(3, 2));
    drive_pad(pad_clkp_, sc_dt::sc_logic(c.get_bit(0)), st_clk);
    drive_pad(pad_clkn_, sc_dt::sc_logic(c.get_bit(1)), st_clk);

    const sc_dt::sc_lv<16> d = dat_pad.read();
    vl::sres* pads_p[4] = {&pad_dat0p_, &pad_dat1p_, &pad_dat2p_, &pad_dat3p_};
    vl::sres* pads_n[4] = {&pad_dat0n_, &pad_dat1n_, &pad_dat2n_, &pad_dat3n_};
    for (int x = 0; x < 4; x++) {
        const int st = drive_strength(d.range(4 * x + 3, 4 * x + 2));
        drive_pad(*pads_p[x], sc_dt::sc_logic(d.get_bit(4 * x)), st);
        drive_pad(*pads_n[x], sc_dt::sc_logic(d.get_bit(4 * x + 1)), st);
    }
}

void csi2rx_phy_harness::split_forcerxmode() {
    const sc_dt::sc_lv<4> v = forcerxmode.read();
    for (int x = 0; x < 4; x++) forcerxmode_b_[x].write(sc_dt::sc_logic(v.get_bit(x)));
}

void csi2rx_phy_harness::copy_internal_flags() {
    const mipirxphy& p = *phy;
    ulpsactivenotclk.write(p.nc_u_mipi_4_rx_dphy_ns_ulpsactivenotclk.read());
    ulpsactivenot_0.write(p.nc_u_mipi_4_rx_dphy_ns_ulpsactivenot_0.read());
    ulpsactivenot_1.write(p.nc_u_mipi_4_rx_dphy_ns_ulpsactivenot_1.read());
    ulpsactivenot_2.write(p.nc_u_mipi_4_rx_dphy_ns_ulpsactivenot_2.read());
    ulpsactivenot_3.write(p.nc_u_mipi_4_rx_dphy_ns_ulpsactivenot_3.read());
    state_main.write(p.u_mipi_4_rx_dphy_ns->mipi_if_inst->state_main.read());
}
