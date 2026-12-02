// File        : csi2rx_phy_harness_export.cpp
// Description : Makes csi2rx_phy_harness instantiable from SystemVerilog under Xcelium.
//               Compiled only in the Xcelium build; the stand-alone SystemC build does not use it.

#include "csi2rx_phy_harness.h"

#include <cstdio>
#include <exception>

namespace {

// With a SystemVerilog top there is no sc_main to set the time resolution, and the kernel fixes it
// before the harness is constructed. This object sets 1 fs when the library is loaded, which is
// the earliest point the harness code runs.
struct set_fs_resolution {
    set_fs_resolution() {
        try {
            sc_core::sc_set_time_resolution(1, sc_core::SC_FS);
            std::printf("csi2rx_phy_harness: time resolution set to 1 fs at load\n");
        } catch (const std::exception& e) {
            std::printf("csi2rx_phy_harness: time resolution not set at load: %s\n", e.what());
        } catch (...) {
            std::printf("csi2rx_phy_harness: time resolution not set at load\n");
        }
        std::fflush(stdout);
    }
};
const set_fs_resolution set_fs_at_load;

}  // namespace

NCSC_MODULE_EXPORT(csi2rx_phy_harness)
