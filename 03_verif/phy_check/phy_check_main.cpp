// File        : phy_check_main.cpp
// Description : Stand-alone check of the mipirxphy D-PHY RX model through csi2rx_phy_harness.
//               Powers the PHY, releases its reset, waits for Stop State, starts the clock lane in
//               continuous HS mode, sends HS bursts on the enabled data lanes and compares the bytes
//               seen on the PPI with the bytes sent. Line timing follows D-PHY v1.1 Table 14.
//               With --deskew, an initial skew calibration burst (16 UI of ones, then a 0101 clock
//               pattern, D-PHY v2.5 section 6.12) is sent before the data bursts; it must raise
//               rxskewcalhs and give no byte and no SoT indication on any lane.
//               Each rxactivehs period of a lane is reported with its byte count and its rxsynchs,
//               errsoths and errsotsynchs pulses. A data burst passes with one rxsynchs pulse, no
//               SoT error and every payload byte matching. The start skew between lanes is reported
//               for information; the controller absorbs it.
//               Before the PHY leaves shutdown, the PHY test registers of the integrated design are
//               written (see k_system_regs), then the --reg list.
//               The lanes are enabled before the reset release, or 1 us after it with
//               --enable-after-reset. --rst-pulse-ns W uses the controller's bring-up order: release
//               with the lanes off, rstz low for W ns 1 us later, lanes on 1 us after that.
//               --reinit-ns W: after the bursts the clock lane goes back to LP-11 and rstz is pulsed
//               low for W ns with the lanes on; the PHY must start up again and receive the bursts
//               once more.
// Run         : phy_check [--rate MBPS] [--hsfreq CODE] [--lanes N] [--bytes N] [--bursts N]
//                         [--deskew [--deskew-ui N]] [--enable-after-reset] [--rst-pulse-ns W]
//                         [--reinit-ns W] [--clock-lead-us T]
//                         [--no-system-regs] [--reg ADDR=DATA]... [--max-us T] [--seed N]
//                         [--vcd FILE [--trace TEXT]...]
//               Lanes not enabled must stay silent on the PPI.
//               --no-system-regs keeps the PHY test registers at their reset values.
//               --trace adds to the VCD every one-bit signal of the model whose name contains TEXT.
//               When the environment variable PHY_CHECK_ARGS is set, the options are read from it
//               and the command line is ignored (a simulator may pass its own arguments to sc_main).
//               The last line is "phy_check PASS" or "phy_check FAIL".

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <map>
#include <sstream>
#include <string>
#include <vector>

#include "csi2rx_phy_harness.h"

using sc_core::sc_time;
using sc_core::SC_FS;
using sc_core::SC_NS;
using sc_core::SC_US;
using sc_dt::sc_logic;
using sc_dt::sc_lv;

namespace {

struct options {
    int rate_mbps = 1500;
    int hsfreq = -1;  // -1: taken from the rate table
    int lanes = 4;
    int bytes = 32;
    int bursts = 2;
    bool enable_after_reset = false;
    int rst_pulse_ns = 0;  // 0: no reset pulse between the release and the lane enable
    int reinit_ns = 0;     // 0: no re-initialisation after the bursts
    bool system_regs = true;
    bool deskew = false;
    int deskew_ui = 32768;        // initial calibration: at least 2^15 UI
    double clock_lead_us = 1.0;   // from rxclkactivehs high to the first burst
    double max_us = 3000.0;
    unsigned seed = 1;
    std::string vcd;
    std::vector<std::string> trace;  // name fragments of model signals added to the VCD
    std::vector<std::pair<unsigned, unsigned>> regs;
};

// Adds to the trace file every one-bit signal below obj whose name contains one of the fragments;
// the signal is traced under its local name. Returns the number of signals added.
int trace_matching(sc_core::sc_trace_file* tf, const sc_core::sc_object* obj, const std::vector<std::string>& frags) {
    int n = 0;
    for (const sc_core::sc_object* c : obj->get_child_objects()) {
        const std::string name = c->name();
        const auto* s = dynamic_cast<const sc_core::sc_signal_in_if<sc_dt::sc_logic>*>(c);
        if (s) {
            for (const std::string& f : frags)
                if (name.find(f) != std::string::npos) {
                    sc_core::sc_trace(tf, *s, name.substr(name.rfind('.') + 1));
                    n++;
                    break;
                }
        }
        n += trace_matching(tf, c, frags);
    }
    return n;
}

// PHY test registers written before the PHY leaves shutdown, as the SoC does in the integrated
// design. RDWR_RX_SYS_8 (0x009) = 0x11 sets noalign_error, so that errsotsynchs_x reports only the
// SoT synchronisation of lane x, the per-lane meaning used by the controller, which also removes
// the skew between lanes itself; the other fields keep their reset values (reset value 0x01).
const std::vector<std::pair<unsigned, unsigned>> k_system_regs = {{0x009, 0x11}};

// hsfreqrange codes for the line rates used here (Mb/s), from the decode table of the PHY interface
// (dwc_mipi_4_rx_dphy_ns_if.v). Up to 1500 Mb/s the PHY is in compatibility mode and calibrates the
// skew itself at start-up; from 1550 Mb/s it expects a skew calibration burst from the transmitter.
int hsfreq_for_rate(int mbps) {
    static const std::map<int, int> table = {{500, 0x26}, {1000, 0x0A}, {1500, 0x2C}, {1800, 0x0E}, {2000, 0x0F}};
    auto it = table.find(mbps);
    return it == table.end() ? -1 : it->second;
}

double now_us() { return sc_core::sc_time_stamp().to_seconds() * 1e6; }

// Pad drive kinds, as decoded by the harness.
enum { DRV_OFF = 0, DRV_LP = 1, DRV_HS = 2 };

// One rxactivehs period of a data lane as seen on the PPI. Pulse counts are in rxbyteclkhs cycles.
struct ppi_period {
    double start_us = 0.0;
    int sync = 0;
    int errsot = 0;
    int errsotsync = 0;
    std::vector<unsigned> bytes;  // 0x100 marks a byte with X or Z bits

    bool carries_data() const { return !bytes.empty() || sync || errsot || errsotsync; }
};

// Period tracking of one data lane.
struct lane_track {
    bool active_prev = false;
    bool open = false;         // flags and bytes go to the last period
    bool seen_active = false;  // the open period has seen rxactivehs high
    int pre_cycles = 0;        // samples since a flag opened the period before rxactivehs rose
};

// Byte clock cycles that a period opened by a flag waits for rxactivehs to rise.
constexpr int PRE_ACTIVE_CYCLES = 4;

}  // namespace

SC_MODULE(phy_check_top) {
    csi2rx_phy_harness harness{"harness"};

    // ---- inputs of the harness
    sc_core::sc_signal<sc_lv<4>> clk_pad{"clk_pad"};
    sc_core::sc_signal<sc_lv<16>> dat_pad{"dat_pad"};
    sc_core::sc_signal<sc_logic> cfg_clk{"cfg_clk"}, ref_clk{"ref_clk"};
    sc_core::sc_signal<sc_logic> rstz{"rstz"}, shutdownz{"shutdownz"}, enableclk{"enableclk"};
    sc_core::sc_signal<sc_lv<4>> enable{"enable"}, forcerxmode{"forcerxmode"};
    sc_core::sc_signal<sc_lv<7>> hsfreqrange{"hsfreqrange"};
    sc_core::sc_signal<sc_lv<8>> cfgclkfreqrange{"cfgclkfreqrange"};
    sc_core::sc_signal<sc_logic> testclk{"testclk"}, testclr{"testclr"}, testen{"testen"};
    sc_core::sc_signal<sc_lv<8>> testdin{"testdin"};

    // ---- outputs of the harness
    sc_core::sc_signal_rv<8> testdout{"testdout"};
    sc_core::sc_signal_resolved rxbyteclkhs{"rxbyteclkhs"}, rxclkactivehs{"rxclkactivehs"};
    sc_core::sc_signal_resolved rxulpsclknot{"rxulpsclknot"}, stopstateclk{"stopstateclk"};
    sc_core::sc_signal_resolved ulpsactivenotclk{"ulpsactivenotclk"}, rxskewcalhs{"rxskewcalhs"};
    sc_core::sc_vector<sc_core::sc_signal_rv<8>> rxdatahs{"rxdatahs", 4};
    sc_core::sc_vector<sc_core::sc_signal_resolved> rxvalidhs{"rxvalidhs", 4}, rxactivehs{"rxactivehs", 4};
    sc_core::sc_vector<sc_core::sc_signal_resolved> rxsynchs{"rxsynchs", 4}, errsoths{"errsoths", 4};
    sc_core::sc_vector<sc_core::sc_signal_resolved> errsotsynchs{"errsotsynchs", 4};
    sc_core::sc_vector<sc_core::sc_signal_resolved> stopstatedata{"stopstatedata", 4};
    sc_core::sc_vector<sc_core::sc_signal_resolved> ulpsactivenot{"ulpsactivenot", 4};
    sc_core::sc_vector<sc_core::sc_signal_resolved> rxclkesc{"rxclkesc", 4}, rxvalidesc{"rxvalidesc", 4};
    sc_core::sc_vector<sc_core::sc_signal_resolved> rxlpdtesc{"rxlpdtesc", 4}, rxulpsesc{"rxulpsesc", 4};
    sc_core::sc_vector<sc_core::sc_signal_resolved> erresc{"erresc", 4}, errsyncesc{"errsyncesc", 4};
    sc_core::sc_vector<sc_core::sc_signal_resolved> errcontrol{"errcontrol", 4};
    sc_core::sc_vector<sc_core::sc_signal_rv<8>> rxdataesc{"rxdataesc", 4};
    sc_core::sc_vector<sc_core::sc_signal_rv<4>> rxtriggeresc{"rxtriggeresc", 4};
    sc_core::sc_signal_rv<4> state_main{"state_main"};

    // ---- run settings and results
    options opt;
    sc_time ui;
    sc_time clock_t0;
    sc_core::sc_event start_clock_ev, clock_stopped_ev;
    bool stop_clock = false;
    std::vector<std::vector<std::vector<unsigned>>> sent;  // [burst][lane][byte]
    std::vector<std::vector<ppi_period>> seen;              // [lane][period]
    std::vector<lane_track> track;                          // [lane]
    int skewcal_pulses = 0;
    bool skewcal_prev = false;
    bool done = false;
    bool startup_ok = false;
    double startup_us = 0.0;
    std::vector<double> startup_len_us;  // [start-up]: from the last reset release to Stop State
    std::vector<std::pair<double, double>> deskew_win;  // PPI periods starting here belong to a skew burst
    // state at the end of the re-initialisation pulse
    bool reinit_done = false;
    std::string reinit_state_main;
    bool reinit_stop_low = false;
    std::chrono::steady_clock::time_point wall_start;
    double startup_wall_s = 0.0;

    SC_HAS_PROCESS(phy_check_top);
    phy_check_top(sc_core::sc_module_name nm, const options& o) : sc_core::sc_module(nm), opt(o) {
        bind_harness();
        const int rate = opt.rate_mbps;
        ui = sc_time(static_cast<double>((1000000000LL + rate / 2) / rate), SC_FS);
        seen.assign(4, {});
        track.assign(4, {});

        SC_THREAD(gen_cfg_clk);
        SC_THREAD(clock_lane);
        SC_THREAD(scenario);
        SC_METHOD(ppi_monitor);
        sensitive << rxbyteclkhs.posedge_event();
        dont_initialize();
        SC_METHOD(status_log);
        sensitive << state_main << stopstateclk << rxclkactivehs << rxulpsclknot << ulpsactivenotclk
                  << stopstatedata[0] << stopstatedata[1] << stopstatedata[2] << stopstatedata[3];
        dont_initialize();
    }

    void bind_harness() {
        csi2rx_phy_harness& h = harness;
        h.clk_pad(clk_pad);
        h.dat_pad(dat_pad);
        h.cfg_clk(cfg_clk);
        h.ref_clk(ref_clk);
        h.rstz(rstz);
        h.shutdownz(shutdownz);
        h.enableclk(enableclk);
        h.enable(enable);
        h.forcerxmode(forcerxmode);
        h.hsfreqrange(hsfreqrange);
        h.cfgclkfreqrange(cfgclkfreqrange);
        h.testclk(testclk);
        h.testclr(testclr);
        h.testen(testen);
        h.testdin(testdin);
        h.testdout(testdout);
        h.rxbyteclkhs(rxbyteclkhs);
        h.rxclkactivehs(rxclkactivehs);
        h.rxulpsclknot(rxulpsclknot);
        h.stopstateclk(stopstateclk);
        h.ulpsactivenotclk(ulpsactivenotclk);
        h.rxskewcalhs(rxskewcalhs);
        h.rxdatahs_0(rxdatahs[0]);
        h.rxdatahs_1(rxdatahs[1]);
        h.rxdatahs_2(rxdatahs[2]);
        h.rxdatahs_3(rxdatahs[3]);
        h.rxvalidhs_0(rxvalidhs[0]);
        h.rxvalidhs_1(rxvalidhs[1]);
        h.rxvalidhs_2(rxvalidhs[2]);
        h.rxvalidhs_3(rxvalidhs[3]);
        h.rxactivehs_0(rxactivehs[0]);
        h.rxactivehs_1(rxactivehs[1]);
        h.rxactivehs_2(rxactivehs[2]);
        h.rxactivehs_3(rxactivehs[3]);
        h.rxsynchs_0(rxsynchs[0]);
        h.rxsynchs_1(rxsynchs[1]);
        h.rxsynchs_2(rxsynchs[2]);
        h.rxsynchs_3(rxsynchs[3]);
        h.errsoths_0(errsoths[0]);
        h.errsoths_1(errsoths[1]);
        h.errsoths_2(errsoths[2]);
        h.errsoths_3(errsoths[3]);
        h.errsotsynchs_0(errsotsynchs[0]);
        h.errsotsynchs_1(errsotsynchs[1]);
        h.errsotsynchs_2(errsotsynchs[2]);
        h.errsotsynchs_3(errsotsynchs[3]);
        h.stopstatedata_0(stopstatedata[0]);
        h.stopstatedata_1(stopstatedata[1]);
        h.stopstatedata_2(stopstatedata[2]);
        h.stopstatedata_3(stopstatedata[3]);
        h.ulpsactivenot_0(ulpsactivenot[0]);
        h.ulpsactivenot_1(ulpsactivenot[1]);
        h.ulpsactivenot_2(ulpsactivenot[2]);
        h.ulpsactivenot_3(ulpsactivenot[3]);
        h.rxclkesc_0(rxclkesc[0]);
        h.rxclkesc_1(rxclkesc[1]);
        h.rxclkesc_2(rxclkesc[2]);
        h.rxclkesc_3(rxclkesc[3]);
        h.rxdataesc_0(rxdataesc[0]);
        h.rxdataesc_1(rxdataesc[1]);
        h.rxdataesc_2(rxdataesc[2]);
        h.rxdataesc_3(rxdataesc[3]);
        h.rxvalidesc_0(rxvalidesc[0]);
        h.rxvalidesc_1(rxvalidesc[1]);
        h.rxvalidesc_2(rxvalidesc[2]);
        h.rxvalidesc_3(rxvalidesc[3]);
        h.rxlpdtesc_0(rxlpdtesc[0]);
        h.rxlpdtesc_1(rxlpdtesc[1]);
        h.rxlpdtesc_2(rxlpdtesc[2]);
        h.rxlpdtesc_3(rxlpdtesc[3]);
        h.rxulpsesc_0(rxulpsesc[0]);
        h.rxulpsesc_1(rxulpsesc[1]);
        h.rxulpsesc_2(rxulpsesc[2]);
        h.rxulpsesc_3(rxulpsesc[3]);
        h.rxtriggeresc_0(rxtriggeresc[0]);
        h.rxtriggeresc_1(rxtriggeresc[1]);
        h.rxtriggeresc_2(rxtriggeresc[2]);
        h.rxtriggeresc_3(rxtriggeresc[3]);
        h.erresc_0(erresc[0]);
        h.erresc_1(erresc[1]);
        h.erresc_2(erresc[2]);
        h.erresc_3(erresc[3]);
        h.errsyncesc_0(errsyncesc[0]);
        h.errsyncesc_1(errsyncesc[1]);
        h.errsyncesc_2(errsyncesc[2]);
        h.errsyncesc_3(errsyncesc[3]);
        h.errcontrol_0(errcontrol[0]);
        h.errcontrol_1(errcontrol[1]);
        h.errcontrol_2(errcontrol[2]);
        h.errcontrol_3(errcontrol[3]);
        h.state_main(state_main);
    }

    // ---------------------------------------------------------------------------------------- clocks
    // cfg_clk and the reference clock run at 27 MHz.
    void gen_cfg_clk() {
        const sc_time half(18518518.0, SC_FS);
        bool v = false;
        while (true) {
            cfg_clk.write(v ? sc_dt::SC_LOGIC_1 : sc_dt::SC_LOGIC_0);
            ref_clk.write(v ? sc_dt::SC_LOGIC_1 : sc_dt::SC_LOGIC_0);
            wait(half);
            v = !v;
        }
    }

    // ---------------------------------------------------------------------------------------- lanes
    // Pad pair control {drv[1:0], n, p}, as decoded by the harness.
    static unsigned pad_ctrl(int drv, bool p, bool n) {
        return (static_cast<unsigned>(drv) << 2) | (n ? 2u : 0u) | (p ? 1u : 0u);
    }

    void set_clk_lane(int drv, bool p, bool n) { clk_pad.write(sc_lv<4>(pad_ctrl(drv, p, n))); }

    // Same line state on every data lane selected by mask; other lanes stay in LP-11.
    void set_data_lanes(unsigned mask, int drv, const std::vector<int>& p_bits, const std::vector<int>& n_bits) {
        unsigned v = 0;
        for (int x = 0; x < 4; x++) {
            const bool sel = (mask >> x) & 1u;
            const unsigned c = sel ? pad_ctrl(drv, p_bits[x] != 0, n_bits[x] != 0) : pad_ctrl(DRV_LP, true, true);
            v |= c << (4 * x);
        }
        dat_pad.write(sc_lv<16>(v));
    }

    void data_lp(unsigned mask, int p, int n) { set_data_lanes(mask, DRV_LP, {p, p, p, p}, {n, n, n, n}); }

    // Clock lane: LP-11 until requested, then HS entry and a continuous DDR clock until stop_clock
    // is set, then HS-0 trail and LP-11 again.
    void clock_lane() {
        while (true) {
            set_clk_lane(DRV_LP, true, true);
            wait(start_clock_ev);
            set_clk_lane(DRV_LP, false, true);  // LP-01, HS request
            wait(100, SC_NS);                   // T_LPX
            set_clk_lane(DRV_LP, false, false);  // LP-00, bridge
            wait(60, SC_NS);                     // T_CLK-PREPARE
            set_clk_lane(DRV_HS, false, true);   // HS-0
            wait(300, SC_NS);                    // T_CLK-ZERO
            clock_t0 = sc_core::sc_time_stamp();
            bool level = true;
            while (!stop_clock) {
                set_clk_lane(DRV_HS, level, !level);
                wait(ui);
                level = !level;
            }
            set_clk_lane(DRV_HS, false, true);  // HS-0
            wait(80, SC_NS);                    // T_CLK-TRAIL
            set_clk_lane(DRV_LP, true, true);   // LP-11
            wait(200, SC_NS);                   // T_HS-EXIT
            stop_clock = false;
            clock_stopped_ev.notify(sc_core::SC_ZERO_TIME);
        }
    }

    // Wait for the next data bit boundary, half a UI after a clock edge.
    void align_to_bit() {
        const sc_dt::uint64 u = ui.value();
        const sc_dt::uint64 t = sc_core::sc_time_stamp().value() - clock_t0.value();
        const sc_dt::uint64 half = u / 2;
        sc_dt::uint64 next = (t <= half) ? half : ((t - half + u - 1) / u) * u + half;
        wait(sc_time::from_value(next - t));
    }

    // HS-0 leader, the given bit sequence per lane, trail. Only the bit sequences differ between
    // a data burst and a skew calibration burst.
    void hs_sequence(unsigned mask, std::vector<std::vector<int>> payload) {
        const double ui_ns = ui.to_seconds() * 1e9;
        data_lp(mask, 0, 1);                            // LP-01
        wait(100, SC_NS);                               // T_LPX
        data_lp(mask, 0, 0);                            // LP-00
        wait(sc_time(60.0 + 5.0 * ui_ns, SC_NS));       // T_HS-PREPARE
        align_to_bit();
        const int n_zero = static_cast<int>(200.0 / ui_ns) + 1;  // T_HS-ZERO
        const int n_trail = static_cast<int>(80.0 / ui_ns) + 1;  // T_HS-TRAIL
        std::vector<std::vector<int>> bits(4);
        for (int x = 0; x < 4; x++) {
            bits[x].assign(n_zero, 0);
            bits[x].insert(bits[x].end(), payload[x].begin(), payload[x].end());
            const int last = bits[x].back();
            for (int i = 0; i < n_trail; i++) bits[x].push_back(last ? 0 : 1);
        }
        for (size_t i = 0; i < bits[0].size(); i++) {
            std::vector<int> p(4), n(4);
            for (int x = 0; x < 4; x++) {
                p[x] = bits[x][i];
                n[x] = !bits[x][i];
            }
            set_data_lanes(mask, DRV_HS, p, n);
            wait(ui);
        }
        data_lp(mask, 1, 1);  // LP-11
        wait(200, SC_NS);     // T_HS-EXIT
    }

    // Data burst: sync sequence 00011101 (0xB8 LSB first), then lane x carries bytes[x], LSB first.
    void hs_burst(unsigned mask, const std::vector<std::vector<unsigned>>& bytes) {
        std::vector<std::vector<int>> payload(4);
        for (int x = 0; x < 4; x++) {
            for (int b = 0; b < 8; b++) payload[x].push_back((0xB8 >> b) & 1);
            for (unsigned v : bytes[x])
                for (int b = 0; b < 8; b++) payload[x].push_back((v >> b) & 1);
        }
        hs_sequence(mask, payload);
    }

    // Skew calibration burst: 16 UI of ones, then the 0101 clock pattern for n_ui UI.
    void deskew_burst(unsigned mask, int n_ui) {
        std::vector<std::vector<int>> payload(4);
        for (int x = 0; x < 4; x++) {
            payload[x].assign(16, 1);
            for (int i = 0; i < n_ui; i++) payload[x].push_back(i & 1);
        }
        hs_sequence(mask, payload);
    }

    // ---------------------------------------------------------------------------------------- test interface
    void testclk_edge(bool rise) {
        testclk.write(rise ? sc_dt::SC_LOGIC_1 : sc_dt::SC_LOGIC_0);
        wait(50, SC_NS);
    }

    // Register write: code on a falling edge with testen high, data on a rising edge with testen low.
    void test_write(unsigned addr, unsigned data) {
        testen.write(sc_dt::SC_LOGIC_1);
        testdin.write(sc_lv<8>(0));
        testclk_edge(true);
        testclk_edge(false);
        testen.write(sc_dt::SC_LOGIC_0);
        testdin.write(sc_lv<8>((addr >> 8) & 0xF));
        testclk_edge(true);
        testen.write(sc_dt::SC_LOGIC_1);
        testdin.write(sc_lv<8>(addr & 0xFF));
        testclk_edge(false);
        testen.write(sc_dt::SC_LOGIC_0);
        testdin.write(sc_lv<8>(data & 0xFF));
        testclk_edge(true);
        testclk_edge(false);
    }

    // ---------------------------------------------------------------------------------------- scenario
    bool wait_until(const std::function<bool()>& cond, double timeout_us) {
        const double end = now_us() + timeout_us;
        while (!cond()) {
            if (now_us() > end) return false;
            wait(100, SC_NS);
        }
        return true;
    }

    static bool is1(const sc_core::sc_signal_resolved& s) { return s.read() == sc_dt::SC_LOGIC_1; }

    void scenario() {
        const unsigned mask = (1u << opt.lanes) - 1u;
        const int code = opt.hsfreq >= 0 ? opt.hsfreq : hsfreq_for_rate(opt.rate_mbps);

        // Power-up state: PHY in reset and shut down, test registers cleared, all lanes in LP-11.
        rstz.write(sc_dt::SC_LOGIC_0);
        shutdownz.write(sc_dt::SC_LOGIC_0);
        testclr.write(sc_dt::SC_LOGIC_1);
        testclk.write(sc_dt::SC_LOGIC_0);
        testen.write(sc_dt::SC_LOGIC_0);
        testdin.write(sc_lv<8>(0));
        enableclk.write(sc_dt::SC_LOGIC_0);
        enable.write(sc_lv<4>(0));
        forcerxmode.write(sc_lv<4>(0));
        hsfreqrange.write(sc_lv<7>(code));
        cfgclkfreqrange.write(sc_lv<8>((27 - 17) * 4));
        data_lp(0xF, 1, 1);
        const char* order = opt.rst_pulse_ns > 0      ? "release, reset pulse, enable"
                            : opt.enable_after_reset ? "enable-after-reset"
                                                     : "enable-before-reset";
        std::printf("[%10.3f us] config rate=%d Mb/s hsfreqrange=0x%02X lanes=%d ui=%.1f ps order=%s", now_us(),
                    opt.rate_mbps, code, opt.lanes, ui.to_seconds() * 1e12, order);
        if (opt.rst_pulse_ns > 0) std::printf(" reset-pulse=%d ns", opt.rst_pulse_ns);
        if (opt.reinit_ns > 0) std::printf(" reinit-pulse=%d ns", opt.reinit_ns);
        std::printf("\n");

        wait(1, SC_US);
        testclr.write(sc_dt::SC_LOGIC_0);
        wait(200, SC_NS);
        std::vector<std::pair<unsigned, unsigned>> regs;
        if (opt.system_regs) regs = k_system_regs;
        regs.insert(regs.end(), opt.regs.begin(), opt.regs.end());
        for (const auto& r : regs) {
            test_write(r.first, r.second);
            std::printf("[%10.3f us] test register 0x%03X <= 0x%02X\n", now_us(), r.first, r.second);
        }

        const bool enable_after = opt.enable_after_reset || opt.rst_pulse_ns > 0;
        if (!enable_after) {
            enableclk.write(sc_dt::SC_LOGIC_1);
            enable.write(sc_lv<4>(mask));
        }
        wait(200, SC_NS);
        shutdownz.write(sc_dt::SC_LOGIC_1);
        wait(200, SC_NS);
        rstz.write(sc_dt::SC_LOGIC_1);
        double release_us = now_us();
        std::printf("[%10.3f us] reset released\n", now_us());
        if (opt.rst_pulse_ns > 0) {
            wait(1, SC_US);
            rstz_pulse(opt.rst_pulse_ns);
            release_us = now_us();
        }
        if (enable_after) {
            wait(1, SC_US);
            enableclk.write(sc_dt::SC_LOGIC_1);
            enable.write(sc_lv<4>(mask));
            std::printf("[%10.3f us] lanes enabled\n", now_us());
        }

        unsigned lfsr = opt.seed ? opt.seed : 1u;
        startup_ok = bring_up(mask, release_us, true, lfsr);
        if (startup_ok && opt.reinit_ns > 0) {
            // Sensor stops streaming (clock lane to LP-11), then a reset request with the lanes on.
            stop_clock = true;
            wait(clock_stopped_ev);
            std::printf("[%10.3f us] clock lane in LP-11\n", now_us());
            wait(1, SC_US);
            rstz_pulse(opt.reinit_ns, true);
            reinit_done = true;
            startup_ok = bring_up(mask, now_us(), false, lfsr);
        }
        finish();
    }

    // rstz low for width_ns. With check, state_main and the Stop State of the enabled lanes are
    // sampled just before the release.
    void rstz_pulse(int width_ns, bool check = false) {
        rstz.write(sc_dt::SC_LOGIC_0);
        std::printf("[%10.3f us] reset asserted for %d ns\n", now_us(), width_ns);
        wait(sc_time(static_cast<double>(width_ns) - 0.001, SC_NS));
        if (check) {
            reinit_state_main = state_main.read().to_string();
            reinit_stop_low = stopstateclk.read() == sc_dt::SC_LOGIC_0;
            for (int x = 0; x < opt.lanes; x++)
                if (stopstatedata[x].read() != sc_dt::SC_LOGIC_0) reinit_stop_low = false;
            std::printf("[%10.3f us] end of reset pulse: state_main=%s stop state %s\n", now_us(),
                        reinit_state_main.c_str(), reinit_stop_low ? "low on all enabled lanes" : "NOT low");
        }
        wait(sc_time(0.001, SC_NS));
        rstz.write(sc_dt::SC_LOGIC_1);
        std::printf("[%10.3f us] reset released\n", now_us());
    }

    // Stop State on the clock lane and the enabled data lanes, then clock lane in HS, optional skew
    // calibration burst and the data bursts. release_us: last reset release, for the start-up time.
    bool bring_up(unsigned mask, double release_us, bool first, unsigned& lfsr) {
        const bool ok = wait_until(
            [&] {
                if (!is1(stopstateclk)) return false;
                for (int x = 0; x < opt.lanes; x++)
                    if (!is1(stopstatedata[x])) return false;
                return true;
            },
            opt.max_us);
        startup_len_us.push_back(now_us() - release_us);
        const double wall = std::chrono::duration<double>(std::chrono::steady_clock::now() - wall_start).count();
        if (first) {
            startup_us = now_us();
            startup_wall_s = wall;
        }
        std::printf("[%10.3f us] stop state %s, %.1f us after the reset release (wall %.1f s)\n", now_us(),
                    ok ? "reached" : "NOT reached", startup_len_us.back(), wall);
        if (!ok) return false;

        start_clock_ev.notify(sc_core::SC_ZERO_TIME);
        const bool clk_ok = wait_until([&] { return is1(rxclkactivehs); }, 50.0);
        std::printf("[%10.3f us] rxclkactivehs %s\n", now_us(), clk_ok ? "high" : "NOT high");
        wait(sc_time(opt.clock_lead_us, SC_US));

        if (opt.deskew) {
            std::printf("[%10.3f us] skew calibration burst, %d UI\n", now_us(), opt.deskew_ui);
            const double t0 = now_us();
            deskew_burst(mask, opt.deskew_ui);
            deskew_win.push_back({t0, now_us() + 1.0});
            wait(2, SC_US);
        }

        for (int b = 0; b < opt.bursts; b++) {
            std::vector<std::vector<unsigned>> bytes(4);
            for (int x = 0; x < 4; x++)
                for (int i = 0; i < opt.bytes; i++) {
                    lfsr = lfsr * 1103515245u + 12345u;
                    bytes[x].push_back((lfsr >> 16) & 0xFF);
                }
            std::printf("[%10.3f us] burst %zu start\n", now_us(), sent.size());
            sent.push_back(bytes);
            hs_burst(mask, bytes);
            wait(2, SC_US);
        }
        return true;
    }

    void finish() {
        done = true;
        sc_core::sc_stop();
    }

    // ---------------------------------------------------------------------------------------- monitors
    void open_period(int x) {
        seen[x].push_back({});
        seen[x].back().start_us = now_us();
        track[x].open = true;
    }

    // Samples the PPI on the rising edge of rxbyteclkhs, as the controller does. A period opens on a
    // rising edge of rxactivehs, or on a flag or byte while no period is open: the PHY can flag an
    // SoT error before rxactivehs rises, and a period opened that way takes over a rising edge of
    // rxactivehs within PRE_ACTIVE_CYCLES. A period closes after the sample where rxactivehs falls.
    void ppi_monitor() {
        const bool skewcal = is1(rxskewcalhs);
        if (skewcal && !skewcal_prev) skewcal_pulses++;
        skewcal_prev = skewcal;
        for (int x = 0; x < 4; x++) {
            lane_track& t = track[x];
            const bool active = is1(rxactivehs[x]);
            const bool sync = is1(rxsynchs[x]);
            const bool esot = is1(errsoths[x]);
            const bool esync = is1(errsotsynchs[x]);
            const bool valid = is1(rxvalidhs[x]);
            if (t.open && !t.seen_active && !active && ++t.pre_cycles > PRE_ACTIVE_CYCLES) t.open = false;
            if (active && !t.active_prev) {
                if (!t.open || t.seen_active) open_period(x);
                t.seen_active = true;
            } else if (!active && !t.open && (sync || esot || esync || valid)) {
                open_period(x);
                t.seen_active = false;
                t.pre_cycles = 0;
            }
            if (t.open) {
                ppi_period& p = seen[x].back();
                p.sync += sync ? 1 : 0;
                p.errsot += esot ? 1 : 0;
                p.errsotsync += esync ? 1 : 0;
                if (valid) {
                    const sc_lv<8> v = rxdatahs[x].read();
                    p.bytes.push_back(v.is_01() ? v.to_uint() : 0x100u);
                }
            }
            if (!active && t.active_prev) t.open = false;
            t.active_prev = active;
        }
    }

    void status_log() {
        static int lines = 0;
        if (++lines > 400) return;
        std::printf("[%10.3f us] state_main=%s stopstateclk=%c stopstatedata=%c%c%c%c rxclkactivehs=%c "
                    "rxulpsclknot=%c ulpsactivenotclk=%c\n",
                    now_us(), state_main.read().to_string().c_str(), stopstateclk.read().to_char(),
                    stopstatedata[3].read().to_char(), stopstatedata[2].read().to_char(),
                    stopstatedata[1].read().to_char(), stopstatedata[0].read().to_char(),
                    rxclkactivehs.read().to_char(), rxulpsclknot.read().to_char(), ulpsactivenotclk.read().to_char());
    }

    // ---------------------------------------------------------------------------------------- result
    int report() const {
        int errors = 0;
        if (!startup_ok) {
            std::printf("ERROR stop state not reached within %.0f us\n", opt.max_us);
            return 1;
        }
        std::printf("rxskewcalhs pulses=%d\n", skewcal_pulses);
        if (opt.deskew && skewcal_pulses == 0) {
            errors++;
            std::printf("ERROR no rxskewcalhs pulse for the skew calibration burst\n");
        }
        for (size_t k = 0; k < startup_len_us.size(); k++)
            std::printf("start-up %zu: stop state %.1f us after the reset release\n", k, startup_len_us[k]);
        if (opt.reinit_ns > 0) {
            if (!reinit_done) {
                errors++;
                std::printf("ERROR re-initialisation not performed\n");
            } else if (reinit_state_main != "0000" || !reinit_stop_low) {
                errors++;
                std::printf("ERROR reset pulse of %d ns: state_main=%s, stop state %s at its end\n", opt.reinit_ns,
                            reinit_state_main.c_str(), reinit_stop_low ? "low" : "not low");
            } else {
                std::printf("re-initialisation: reset pulse of %d ns returned state_main to 0000 and cleared stop "
                            "state\n",
                            opt.reinit_ns);
            }
        }
        // lanes not enabled stay silent
        for (int x = opt.lanes; x < 4; x++) {
            int active = 0;
            for (const ppi_period& p : seen[x]) active += p.carries_data() ? 1 : 0;
            if (!seen[x].empty()) {
                errors++;
                std::printf("ERROR lane %d is not enabled but shows %zu PPI periods (%d with data)\n", x,
                            seen[x].size(), active);
            }
        }
        const int n_bursts = static_cast<int>(sent.size());
        std::vector<std::vector<double>> burst_start(n_bursts, std::vector<double>(4, -1.0));  // [burst][lane]
        for (int x = 0; x < opt.lanes; x++) {
            int b = 0;  // next data burst expected on this lane
            for (size_t k = 0; k < seen[x].size(); k++) {
                const ppi_period& p = seen[x][k];
                std::printf("lane %d period %zu at %.3f us: bytes=%zu rxsynchs=%d errsoths=%d errsotsynchs=%d\n", x, k,
                            p.start_us, p.bytes.size(), p.sync, p.errsot, p.errsotsync);
                bool in_deskew = false;
                for (const auto& w : deskew_win) in_deskew |= p.start_us >= w.first && p.start_us <= w.second;
                if (in_deskew) {
                    // a skew calibration burst delivers no byte and no SoT indication
                    if (p.carries_data()) {
                        errors++;
                        std::printf("ERROR lane %d: skew calibration burst gave %zu bytes, rxsynchs=%d errsoths=%d "
                                    "errsotsynchs=%d\n",
                                    x, p.bytes.size(), p.sync, p.errsot, p.errsotsync);
                    }
                    continue;
                }
                if (!p.carries_data()) continue;
                if (b >= n_bursts) {
                    errors++;
                    std::printf("ERROR lane %d: period %zu carries data after the last burst\n", x, k);
                    continue;
                }
                burst_start[b][x] = p.start_us;
                if (p.sync != 1 || p.errsot || p.errsotsync) {
                    errors++;
                    std::printf("ERROR lane %d burst %d: expected one rxsynchs pulse and no SoT error\n", x, b);
                }
                const std::vector<unsigned>& exp = sent[b][x];
                const std::vector<unsigned>& got = p.bytes;
                size_t first_bad = exp.size();
                for (size_t i = 0; i < exp.size(); i++)
                    if (i >= got.size() || got[i] != exp[i]) {
                        first_bad = i;
                        break;
                    }
                if (first_bad != exp.size()) {
                    errors++;
                    std::printf("ERROR lane %d burst %d: first mismatch at byte %zu (received %zu bytes)\n", x, b,
                                first_bad, got.size());
                    std::printf("      expected:");
                    for (size_t i = 0; i < exp.size() && i < 12; i++) std::printf(" %02X", exp[i]);
                    std::printf("\n      received:");
                    for (size_t i = 0; i < got.size() && i < 12; i++) {
                        if (got[i] > 0xFF)
                            std::printf(" XX");
                        else
                            std::printf(" %02X", got[i]);
                    }
                    std::printf("\n");
                } else {
                    std::printf("lane %d burst %d: %zu bytes match, %zu extra after payload\n", x, b, exp.size(),
                                got.size() - exp.size());
                }
                b++;
            }
            if (b != n_bursts) {
                errors++;
                std::printf("ERROR lane %d: %d of %d bursts received\n", x, b, n_bursts);
            }
        }
        // Start of each burst per lane, in byte clocks after the earliest lane.
        const double byte_us = 8.0 * ui.to_seconds() * 1e6;
        for (int b = 0; b < n_bursts; b++) {
            double first = -1.0;
            for (int x = 0; x < opt.lanes; x++)
                if (burst_start[b][x] >= 0.0 && (first < 0.0 || burst_start[b][x] < first)) first = burst_start[b][x];
            if (first < 0.0) continue;
            std::printf("burst %d start skew in byte clocks, lane 0..%d:", b, opt.lanes - 1);
            for (int x = 0; x < opt.lanes; x++) {
                if (burst_start[b][x] < 0.0)
                    std::printf(" -");
                else
                    std::printf(" %d", static_cast<int>((burst_start[b][x] - first) / byte_us + 0.5));
            }
            std::printf("\n");
        }
        return errors;
    }
};

namespace {

void usage() {
    std::printf("usage: phy_check [--rate MBPS] [--hsfreq CODE] [--lanes 1|2|4] [--bytes N] [--bursts N]\n"
                "                 [--deskew [--deskew-ui N]] [--enable-after-reset] [--rst-pulse-ns W]\n"
                "                 [--reinit-ns W] [--clock-lead-us T] [--no-system-regs] [--reg ADDR=DATA]...\n"
                "                 [--max-us T] [--seed N]\n"
                "                 [--vcd FILE [--trace TEXT]...]\n");
}

bool parse(int argc, char** argv, options& o) {
    for (int i = 1; i < argc; i++) {
        const std::string a = argv[i];
        auto next = [&](const char* what) -> const char* {
            if (i + 1 >= argc) {
                std::printf("missing value for %s\n", what);
                std::exit(2);
            }
            return argv[++i];
        };
        if (a == "--rate") o.rate_mbps = std::atoi(next("--rate"));
        else if (a == "--hsfreq") o.hsfreq = static_cast<int>(std::strtol(next("--hsfreq"), nullptr, 0));
        else if (a == "--lanes") o.lanes = std::atoi(next("--lanes"));
        else if (a == "--bytes") o.bytes = std::atoi(next("--bytes"));
        else if (a == "--bursts") o.bursts = std::atoi(next("--bursts"));
        else if (a == "--enable-after-reset") o.enable_after_reset = true;
        else if (a == "--rst-pulse-ns") o.rst_pulse_ns = std::atoi(next("--rst-pulse-ns"));
        else if (a == "--reinit-ns") o.reinit_ns = std::atoi(next("--reinit-ns"));
        else if (a == "--no-system-regs") o.system_regs = false;
        else if (a == "--deskew") o.deskew = true;
        else if (a == "--deskew-ui") o.deskew_ui = std::atoi(next("--deskew-ui"));
        else if (a == "--clock-lead-us") o.clock_lead_us = std::atof(next("--clock-lead-us"));
        else if (a == "--max-us") o.max_us = std::atof(next("--max-us"));
        else if (a == "--seed") o.seed = static_cast<unsigned>(std::strtoul(next("--seed"), nullptr, 0));
        else if (a == "--vcd") o.vcd = next("--vcd");
        else if (a == "--trace") o.trace.push_back(next("--trace"));
        else if (a == "--reg") {
            const std::string r = next("--reg");
            const size_t eq = r.find('=');
            if (eq == std::string::npos) return false;
            o.regs.push_back({static_cast<unsigned>(std::strtoul(r.substr(0, eq).c_str(), nullptr, 0)),
                              static_cast<unsigned>(std::strtoul(r.substr(eq + 1).c_str(), nullptr, 0))});
        } else return false;
    }
    if (o.lanes != 1 && o.lanes != 2 && o.lanes != 4) return false;
    if (o.hsfreq < 0 && hsfreq_for_rate(o.rate_mbps) < 0) {
        std::printf("no hsfreqrange code for %d Mb/s; give --hsfreq\n", o.rate_mbps);
        return false;
    }
    return o.bytes > 0 && o.bursts > 0 && o.rst_pulse_ns >= 0 && o.reinit_ns >= 0;
}

}  // namespace

int sc_main(int argc, char** argv) {
    try {
        sc_core::sc_set_time_resolution(1, sc_core::SC_FS);
    } catch (const std::exception& e) {
        std::printf("note: %s\n", e.what());
    }
    std::printf("SystemC %s, time resolution %s\n", sc_core::sc_version(),
                sc_core::sc_get_time_resolution().to_string().c_str());
    if (sc_core::sc_get_time_resolution().to_seconds() > 1.5e-15) {
        std::printf("ERROR the PHY model needs a time resolution of 1 fs\nphy_check FAIL\n");
        return 1;
    }
    sc_core::sc_report_handler::set_actions("/IEEE_Std_1666/deprecated", sc_core::SC_DO_NOTHING);

    // PHY_CHECK_ARGS, when set, replaces the command line.
    std::vector<std::string> env_args;
    std::vector<char*> env_argv;
    const char* env = std::getenv("PHY_CHECK_ARGS");
    if (env) {
        env_args.push_back(argc > 0 ? argv[0] : "phy_check");
        std::istringstream is(env);
        for (std::string w; is >> w;) env_args.push_back(w);
        for (std::string& s : env_args) env_argv.push_back(&s[0]);
        argc = static_cast<int>(env_argv.size());
        argv = env_argv.data();
        std::printf("options from PHY_CHECK_ARGS: %s\n", env);
    }

    options o;
    if (!parse(argc, argv, o)) {
        usage();
        return 2;
    }

    phy_check_top top("top", o);
    sc_core::sc_trace_file* tf = nullptr;
    if (!o.vcd.empty()) {
        tf = sc_core::sc_create_vcd_trace_file(o.vcd.c_str());
        sc_core::sc_trace(tf, top.clk_pad, "clk_pad");
        sc_core::sc_trace(tf, top.dat_pad, "dat_pad");
        sc_core::sc_trace(tf, top.rxbyteclkhs, "rxbyteclkhs");
        sc_core::sc_trace(tf, top.state_main, "state_main");
        for (int x = 0; x < 4; x++) {
            const std::string s = std::to_string(x);
            sc_core::sc_trace(tf, top.rxdatahs[x], "rxdatahs_" + s);
            sc_core::sc_trace(tf, top.rxvalidhs[x], "rxvalidhs_" + s);
            sc_core::sc_trace(tf, top.rxactivehs[x], "rxactivehs_" + s);
            sc_core::sc_trace(tf, top.rxsynchs[x], "rxsynchs_" + s);
            sc_core::sc_trace(tf, top.errsoths[x], "errsoths_" + s);
            sc_core::sc_trace(tf, top.errsotsynchs[x], "errsotsynchs_" + s);
            sc_core::sc_trace(tf, top.stopstatedata[x], "stopstatedata_" + s);
        }
        if (!o.trace.empty())
            std::printf("traced %d model signals\n", trace_matching(tf, &top.harness, o.trace));
    }

    top.wall_start = std::chrono::steady_clock::now();
    sc_core::sc_start(sc_time(o.max_us + 200.0, SC_US));
    const double wall_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - top.wall_start).count();
    if (tf) sc_core::sc_close_vcd_trace_file(tf);

    const double sim_us = now_us();
    // with a re-initialisation the run has two start-ups, so no rate after start-up
    std::printf("simulated %.1f us in %.1f s wall (start-up %.1f us in %.1f s", sim_us, wall_s, top.startup_us,
                top.startup_wall_s);
    if (o.reinit_ns > 0)
        std::printf(")\n");
    else
        std::printf("; after start-up %.2f us/s)\n",
                    wall_s > top.startup_wall_s ? (sim_us - top.startup_us) / (wall_s - top.startup_wall_s) : 0.0);
    const int errors = top.done ? top.report() : 1;
    if (!top.done) std::printf("ERROR scenario did not finish\n");
    std::printf("phy_check %s\n", errors == 0 ? "PASS" : "FAIL");
    return errors == 0 ? 0 : 1;
}
