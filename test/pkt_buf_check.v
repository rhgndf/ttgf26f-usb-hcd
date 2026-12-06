/*
 * Simulation check of the packet buffer's refill timing (usb_regs.v): when
 * the SIE takes a byte to transmit or the SPI port takes a DATA byte, the
 * register holding it must be valid. Hooked up with hierarchical references
 * in tb.v (RTL only) and sw/cosim/cosim_top.v.
 * SPDX-License-Identifier: Apache-2.0
 */
`default_nettype none

module pkt_buf_check (
    input wire clk,
    input wire sie_take,
    input wire sie_ok,
    input wire spi_take,
    input wire host_ok
);
    always @(posedge clk) begin
        if (sie_take && !sie_ok)
            $fatal(1, "%m: SIE took a packet-buffer byte before its refill");
        if (spi_take && !host_ok)
            $fatal(1, "%m: SPI took a DATA byte before its refill");
    end
endmodule
