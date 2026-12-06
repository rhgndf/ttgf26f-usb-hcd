/*
 * Model of the gf180mcu_ocd_ip_sram__sram256x8m8wm1 macro for simulation: the
 * cocotb tests (RTL and gate level) and the Verilator cosim in sw/cosim.
 *
 * RTL: zero delay, inputs sampled at the clock edge.
 *
 * Gate level (GL_TEST): the netlist is simulated with a unit delay per cell
 * and no SDF, so the macro's clock (through the clock tree) and its inputs
 * (flop clock tree, clock-to-Q, logic) arrive a different number of cell
 * delays after the edge, often in the wrong order. The vendor model samples
 * its inputs 100 ps after its clock and so reads the next cycle's address
 * and controls. This model instead samples them at the testbench's clock
 * edge, as STA assumes, and does the access when the macro's clock arrives.
 * Read data appears 4 ns after that (clock-to-Q is 3.9 ns at the fastest
 * corner), so flops clocked later in the same edge still capture the old Q.
 * Real hold and setup timing is checked by STA in the GDS flow.
 *
 * SPDX-License-Identifier: Apache-2.0
 */
`default_nettype none
`ifdef GL_TEST
`timescale 1ns / 1ps
`endif

module gf180mcu_ocd_ip_sram__sram256x8m8wm1 (
`ifdef USE_POWER_PINS
    inout  wire       VDD,
    inout  wire       VSS,
`endif
    input  wire       CLK,
    input  wire       CEN,
    input  wire       GWEN,
    input  wire [7:0] WEN,
    input  wire [7:0] A,
    input  wire [7:0] D,
    output reg  [7:0] Q
);

    reg [7:0] mem [0:255];

    integer i;
    initial begin
        for (i = 0; i < 256; i = i + 1) mem[i] = 8'h00;
        Q = 8'h00;
    end

    // write: bits with WEN low; read: Q <= mem; Q holds on writes and idle
`ifndef GL_TEST
    always @(posedge CLK)
        if (!CEN) begin
            if (!GWEN) mem[A] <= (mem[A] & WEN) | (D & ~WEN);
            else       Q <= mem[A];
        end
`else
    reg       cen_s, gwen_s;
    reg [7:0] wen_s, a_s, d_s;
    always @(posedge tb.clk) begin
        cen_s <= CEN; gwen_s <= GWEN; wen_s <= WEN; a_s <= A; d_s <= D;
    end

    always @(posedge CLK) begin
        #0.1;  // after the sampling above, if the clock tree has no delay
        if (!cen_s) begin
            if (!gwen_s) mem[a_s] = (mem[a_s] & wen_s) | (d_s & ~wen_s);
            else         Q <= #4 mem[a_s];
        end
    end
`endif

endmodule
