/*
 * pkt_ram.v - 128 x 8 packet buffer: the lower half of Open Circuit Design's
 * 3.3 V gf180mcu SRAM macro (gf180mcu_ocd_ip_sram__sram256x8m8wm1, files in
 * macro/). Single port, synchronous: on a clock edge with cen low it writes
 * d (gwen low) or reads into q (gwen high); q holds otherwise. cen must be
 * high before the first access (it is, during reset).
 * SPDX-License-Identifier: Apache-2.0
 */
`default_nettype none

module pkt_ram (
    input  wire       clk,
    input  wire       cen,
    input  wire       gwen,
    input  wire [6:0] a,
    input  wire [7:0] d,
    output wire [7:0] q
);

    gf180mcu_ocd_ip_sram__sram256x8m8wm1 i_sram (
        .CLK  (clk),
        .CEN  (cen),
        .GWEN (gwen),
        .WEN  (8'h00),
        .A    ({1'b0, a}),
        .D    (d),
        .Q    (q)
    );

endmodule
