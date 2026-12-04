// File        : axis_pkg.sv
// Description : axis agent: the ISP side of the AXI4-Stream output. The sink holds TREADY high,
//               the monitor publishes each transfer, and the line builder turns the 16-bit
//               beats into lines of bytes for the stream scoreboard.
`timescale 1ns/1fs

package axis_pkg;

  import uvm_pkg::*;
  `include "uvm_macros.svh"

  typedef logic [7:0] axis_byte_q_t [$];

  `include "axis_item.svh"
  `include "axis_monitor.svh"
  `include "axis_sink.svh"
  `include "axis_line_builder.svh"
  `include "axis_agent.svh"

endpackage
