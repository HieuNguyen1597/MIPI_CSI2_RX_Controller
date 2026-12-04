// File        : irq_if.sv
// Description : Interrupt output of the DUT (sys_clk), sampled by the irq monitor.
`timescale 1ns/1fs

interface irq_if (input logic clk);

  logic irq;

endinterface
