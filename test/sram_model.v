/*
 * Zero-delay model of the gf180mcu_ocd_ip_sram__sram256x8m8wm1 macro for RTL
 * simulation (cocotb, and the Verilator cosim in sw/cosim). The vendor model
 * in macro/ samples its inputs 100 ps after the clock edge, which needs the
 * hold time real gates give it: it is used for the gate-level test only.
 * SPDX-License-Identifier: Apache-2.0
 */
`default_nettype none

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
    always @(posedge CLK)
        if (!CEN) begin
            if (!GWEN) mem[A] <= (mem[A] & WEN) | (D & ~WEN);
            else       Q <= mem[A];
        end

endmodule
