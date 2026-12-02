// File        : csi2rx_phy_harness.h
// Description : SystemC wrapper around the mipirxphy D-PHY RX model for the CSI-2 RX system testbench.
//               - Lane pads are strength-resolved nets. Each pad pair is driven from one 4-bit
//                 control {drv[1:0], n, p}: drv 0 = released, 1 = LP at pull strength, 2 = HS at
//                 strong strength. One control per pair keeps value and strength changing together
//                 across a language boundary. The LP receivers of the model tell LP from HS
//                 signalling by drive strength only.
//               - Supplies are powered, scan / BIST / continuity / PLL inputs are tied inactive.
//               - PPI outputs are brought out under the names used by the PHY; the lane ULPS flags,
//                 which the model leaves unconnected at its top level, are taken from its internal nets.
//               The simulation time resolution must be 1 fs.

#ifndef CSI2RX_PHY_HARNESS_H
#define CSI2RX_PHY_HARNESS_H

#include <memory>

#include "mipirxphy.h"

class csi2rx_phy_harness : public sc_core::sc_module {
public:
    // ---- lane pad controls: [0] p, [1] n, [3:2] drv (0 released, 1 LP, 2 HS)
    sc_core::sc_in<sc_dt::sc_lv<4>> clk_pad{"clk_pad"};   // clock lane
    sc_core::sc_in<sc_dt::sc_lv<16>> dat_pad{"dat_pad"};  // data lane x at [4x+3:4x]

    // ---- clocks, reset and lane control
    sc_core::sc_in<sc_dt::sc_logic> cfg_clk{"cfg_clk"};
    sc_core::sc_in<sc_dt::sc_logic> ref_clk{"ref_clk"};
    sc_core::sc_in<sc_dt::sc_logic> rstz{"rstz"};
    sc_core::sc_in<sc_dt::sc_logic> shutdownz{"shutdownz"};
    sc_core::sc_in<sc_dt::sc_logic> enableclk{"enableclk"};
    sc_core::sc_in<sc_dt::sc_lv<4>> enable{"enable"};
    sc_core::sc_in<sc_dt::sc_lv<4>> forcerxmode{"forcerxmode"};
    sc_core::sc_in<sc_dt::sc_lv<7>> hsfreqrange{"hsfreqrange"};
    sc_core::sc_in<sc_dt::sc_lv<8>> cfgclkfreqrange{"cfgclkfreqrange"};

    // ---- test (register) interface
    sc_core::sc_in<sc_dt::sc_logic> testclk{"testclk"};
    sc_core::sc_in<sc_dt::sc_logic> testclr{"testclr"};
    sc_core::sc_in<sc_dt::sc_logic> testen{"testen"};
    sc_core::sc_in<sc_dt::sc_lv<8>> testdin{"testdin"};
    sc_core::sc_out<sc_dt::sc_lv<8>> testdout{"testdout"};

    // ---- clock lane and common PPI outputs
    sc_core::sc_out<sc_dt::sc_logic> rxbyteclkhs{"rxbyteclkhs"};
    sc_core::sc_out<sc_dt::sc_logic> rxclkactivehs{"rxclkactivehs"};
    sc_core::sc_out<sc_dt::sc_logic> rxulpsclknot{"rxulpsclknot"};
    sc_core::sc_out<sc_dt::sc_logic> stopstateclk{"stopstateclk"};
    sc_core::sc_out<sc_dt::sc_logic> ulpsactivenotclk{"ulpsactivenotclk"};
    sc_core::sc_out<sc_dt::sc_logic> rxskewcalhs{"rxskewcalhs"};

    // ---- data lane HS outputs
    sc_core::sc_out<sc_dt::sc_lv<8>> rxdatahs_0{"rxdatahs_0"};
    sc_core::sc_out<sc_dt::sc_lv<8>> rxdatahs_1{"rxdatahs_1"};
    sc_core::sc_out<sc_dt::sc_lv<8>> rxdatahs_2{"rxdatahs_2"};
    sc_core::sc_out<sc_dt::sc_lv<8>> rxdatahs_3{"rxdatahs_3"};
    sc_core::sc_out<sc_dt::sc_logic> rxvalidhs_0{"rxvalidhs_0"};
    sc_core::sc_out<sc_dt::sc_logic> rxvalidhs_1{"rxvalidhs_1"};
    sc_core::sc_out<sc_dt::sc_logic> rxvalidhs_2{"rxvalidhs_2"};
    sc_core::sc_out<sc_dt::sc_logic> rxvalidhs_3{"rxvalidhs_3"};
    sc_core::sc_out<sc_dt::sc_logic> rxactivehs_0{"rxactivehs_0"};
    sc_core::sc_out<sc_dt::sc_logic> rxactivehs_1{"rxactivehs_1"};
    sc_core::sc_out<sc_dt::sc_logic> rxactivehs_2{"rxactivehs_2"};
    sc_core::sc_out<sc_dt::sc_logic> rxactivehs_3{"rxactivehs_3"};
    sc_core::sc_out<sc_dt::sc_logic> rxsynchs_0{"rxsynchs_0"};
    sc_core::sc_out<sc_dt::sc_logic> rxsynchs_1{"rxsynchs_1"};
    sc_core::sc_out<sc_dt::sc_logic> rxsynchs_2{"rxsynchs_2"};
    sc_core::sc_out<sc_dt::sc_logic> rxsynchs_3{"rxsynchs_3"};
    sc_core::sc_out<sc_dt::sc_logic> errsoths_0{"errsoths_0"};
    sc_core::sc_out<sc_dt::sc_logic> errsoths_1{"errsoths_1"};
    sc_core::sc_out<sc_dt::sc_logic> errsoths_2{"errsoths_2"};
    sc_core::sc_out<sc_dt::sc_logic> errsoths_3{"errsoths_3"};
    sc_core::sc_out<sc_dt::sc_logic> errsotsynchs_0{"errsotsynchs_0"};
    sc_core::sc_out<sc_dt::sc_logic> errsotsynchs_1{"errsotsynchs_1"};
    sc_core::sc_out<sc_dt::sc_logic> errsotsynchs_2{"errsotsynchs_2"};
    sc_core::sc_out<sc_dt::sc_logic> errsotsynchs_3{"errsotsynchs_3"};
    sc_core::sc_out<sc_dt::sc_logic> stopstatedata_0{"stopstatedata_0"};
    sc_core::sc_out<sc_dt::sc_logic> stopstatedata_1{"stopstatedata_1"};
    sc_core::sc_out<sc_dt::sc_logic> stopstatedata_2{"stopstatedata_2"};
    sc_core::sc_out<sc_dt::sc_logic> stopstatedata_3{"stopstatedata_3"};
    sc_core::sc_out<sc_dt::sc_logic> ulpsactivenot_0{"ulpsactivenot_0"};
    sc_core::sc_out<sc_dt::sc_logic> ulpsactivenot_1{"ulpsactivenot_1"};
    sc_core::sc_out<sc_dt::sc_logic> ulpsactivenot_2{"ulpsactivenot_2"};
    sc_core::sc_out<sc_dt::sc_logic> ulpsactivenot_3{"ulpsactivenot_3"};

    // ---- data lane escape mode outputs
    sc_core::sc_out<sc_dt::sc_logic> rxclkesc_0{"rxclkesc_0"};
    sc_core::sc_out<sc_dt::sc_logic> rxclkesc_1{"rxclkesc_1"};
    sc_core::sc_out<sc_dt::sc_logic> rxclkesc_2{"rxclkesc_2"};
    sc_core::sc_out<sc_dt::sc_logic> rxclkesc_3{"rxclkesc_3"};
    sc_core::sc_out<sc_dt::sc_lv<8>> rxdataesc_0{"rxdataesc_0"};
    sc_core::sc_out<sc_dt::sc_lv<8>> rxdataesc_1{"rxdataesc_1"};
    sc_core::sc_out<sc_dt::sc_lv<8>> rxdataesc_2{"rxdataesc_2"};
    sc_core::sc_out<sc_dt::sc_lv<8>> rxdataesc_3{"rxdataesc_3"};
    sc_core::sc_out<sc_dt::sc_logic> rxvalidesc_0{"rxvalidesc_0"};
    sc_core::sc_out<sc_dt::sc_logic> rxvalidesc_1{"rxvalidesc_1"};
    sc_core::sc_out<sc_dt::sc_logic> rxvalidesc_2{"rxvalidesc_2"};
    sc_core::sc_out<sc_dt::sc_logic> rxvalidesc_3{"rxvalidesc_3"};
    sc_core::sc_out<sc_dt::sc_logic> rxlpdtesc_0{"rxlpdtesc_0"};
    sc_core::sc_out<sc_dt::sc_logic> rxlpdtesc_1{"rxlpdtesc_1"};
    sc_core::sc_out<sc_dt::sc_logic> rxlpdtesc_2{"rxlpdtesc_2"};
    sc_core::sc_out<sc_dt::sc_logic> rxlpdtesc_3{"rxlpdtesc_3"};
    sc_core::sc_out<sc_dt::sc_logic> rxulpsesc_0{"rxulpsesc_0"};
    sc_core::sc_out<sc_dt::sc_logic> rxulpsesc_1{"rxulpsesc_1"};
    sc_core::sc_out<sc_dt::sc_logic> rxulpsesc_2{"rxulpsesc_2"};
    sc_core::sc_out<sc_dt::sc_logic> rxulpsesc_3{"rxulpsesc_3"};
    sc_core::sc_out<sc_dt::sc_lv<4>> rxtriggeresc_0{"rxtriggeresc_0"};
    sc_core::sc_out<sc_dt::sc_lv<4>> rxtriggeresc_1{"rxtriggeresc_1"};
    sc_core::sc_out<sc_dt::sc_lv<4>> rxtriggeresc_2{"rxtriggeresc_2"};
    sc_core::sc_out<sc_dt::sc_lv<4>> rxtriggeresc_3{"rxtriggeresc_3"};
    sc_core::sc_out<sc_dt::sc_logic> erresc_0{"erresc_0"};
    sc_core::sc_out<sc_dt::sc_logic> erresc_1{"erresc_1"};
    sc_core::sc_out<sc_dt::sc_logic> erresc_2{"erresc_2"};
    sc_core::sc_out<sc_dt::sc_logic> erresc_3{"erresc_3"};
    sc_core::sc_out<sc_dt::sc_logic> errsyncesc_0{"errsyncesc_0"};
    sc_core::sc_out<sc_dt::sc_logic> errsyncesc_1{"errsyncesc_1"};
    sc_core::sc_out<sc_dt::sc_logic> errsyncesc_2{"errsyncesc_2"};
    sc_core::sc_out<sc_dt::sc_logic> errsyncesc_3{"errsyncesc_3"};
    sc_core::sc_out<sc_dt::sc_logic> errcontrol_0{"errcontrol_0"};
    sc_core::sc_out<sc_dt::sc_logic> errcontrol_1{"errcontrol_1"};
    sc_core::sc_out<sc_dt::sc_logic> errcontrol_2{"errcontrol_2"};
    sc_core::sc_out<sc_dt::sc_logic> errcontrol_3{"errcontrol_3"};

    // ---- observation: main power state of the PHY interface logic
    sc_core::sc_out<sc_dt::sc_lv<4>> state_main{"state_main"};

    SC_HAS_PROCESS(csi2rx_phy_harness);
    explicit csi2rx_phy_harness(sc_core::sc_module_name nm);

    // The model itself, for hierarchical inspection.
    std::unique_ptr<mipirxphy> phy;

private:
    // Lane pads.
    vl::sres pad_clkp_{"pad_clkp"};
    vl::sres pad_clkn_{"pad_clkn"};
    vl::sres pad_dat0p_{"pad_dat0p"};
    vl::sres pad_dat0n_{"pad_dat0n"};
    vl::sres pad_dat1p_{"pad_dat1p"};
    vl::sres pad_dat1n_{"pad_dat1n"};
    vl::sres pad_dat2p_{"pad_dat2p"};
    vl::sres pad_dat2n_{"pad_dat2n"};
    vl::sres pad_dat3p_{"pad_dat3p"};
    vl::sres pad_dat3n_{"pad_dat3n"};

    // Supplies and analog lines.
    sc_core::sc_signal_resolved vdd_{"vdd", sc_dt::SC_LOGIC_1};
    sc_core::sc_signal_resolved vss_{"vss", sc_dt::SC_LOGIC_0};
    sc_core::sc_signal_resolved agnd_{"agnd", sc_dt::SC_LOGIC_0};
    sc_core::sc_signal_resolved atb_{"atb", sc_dt::SC_LOGIC_Z};
    sc_core::sc_signal_resolved rx_atb_line_{"rx_atb_line", sc_dt::SC_LOGIC_Z};
    sc_core::sc_signal_resolved hsddr_clk_m_{"hsddr_clk_m", sc_dt::SC_LOGIC_Z};
    sc_core::sc_signal_resolved hsddr_clk_p_{"hsddr_clk_p", sc_dt::SC_LOGIC_Z};
    sc_core::sc_signal_resolved osc_clk_m_{"osc_clk_m", sc_dt::SC_LOGIC_Z};
    sc_core::sc_signal_resolved osc_clk_p_{"osc_clk_p", sc_dt::SC_LOGIC_Z};

    // Constant inputs.
    sc_core::sc_signal<sc_dt::sc_logic> tie0_{"tie0", sc_dt::SC_LOGIC_0};
    sc_core::sc_signal<sc_dt::sc_logic> tie1_{"tie1", sc_dt::SC_LOGIC_1};
    sc_core::sc_signal<sc_dt::sc_logic> tiez_{"tiez", sc_dt::SC_LOGIC_Z};
    sc_core::sc_signal<sc_dt::sc_lv<2>> tie0_w2_{"tie0_w2", sc_dt::sc_lv<2>(0)};
    sc_core::sc_signal<sc_dt::sc_lv<3>> tie0_w3_{"tie0_w3", sc_dt::sc_lv<3>(0)};
    sc_core::sc_signal<sc_dt::sc_lv<4>> tie0_w4_{"tie0_w4", sc_dt::sc_lv<4>(0)};
    sc_core::sc_signal<sc_dt::sc_lv<6>> tie0_w6_{"tie0_w6", sc_dt::sc_lv<6>(0)};
    sc_core::sc_signal<sc_dt::sc_lv<10>> tie0_w10_{"tie0_w10", sc_dt::sc_lv<10>(0)};
    sc_core::sc_signal<sc_dt::sc_lv<16>> tie0_w16_{"tie0_w16", sc_dt::sc_lv<16>(0)};
    sc_core::sc_signal<sc_dt::sc_lv<17>> tie0_w17_{"tie0_w17", sc_dt::sc_lv<17>(0)};

    // Per-lane force-rx-mode split from the vector input.
    sc_core::sc_vector<sc_core::sc_signal<sc_dt::sc_logic>> forcerxmode_b_{"forcerxmode_b", 4};

    // Unused outputs.
    sc_core::sc_vector<sc_core::sc_signal_resolved> nc1_{"nc1", 48};
    sc_core::sc_vector<sc_core::sc_signal_rv<2>> nc2_{"nc2", 1};
    sc_core::sc_vector<sc_core::sc_signal_rv<3>> nc3_{"nc3", 3};
    sc_core::sc_vector<sc_core::sc_signal_rv<4>> nc4_{"nc4", 1};
    sc_core::sc_vector<sc_core::sc_signal_rv<6>> nc6_{"nc6", 3};
    sc_core::sc_vector<sc_core::sc_signal_rv<7>> nc7_{"nc7", 1};
    sc_core::sc_vector<sc_core::sc_signal_rv<10>> nc10_{"nc10", 2};
    sc_core::sc_vector<sc_core::sc_signal_rv<16>> nc16_{"nc16", 1};
    sc_core::sc_vector<sc_core::sc_signal_rv<17>> nc17_{"nc17", 1};

    void drive_supplies();
    void drive_pads();
    void split_forcerxmode();
    void copy_internal_flags();
};

#endif
