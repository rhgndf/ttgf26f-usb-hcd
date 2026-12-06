/*
 * cosim_top.v - two tt_um_rhgndf_usb_hcd instances on one USB cable.
 *
 *   H: will be put in host mode (by the Linux driver or the selftest host)
 *   D: device mode, driven by the C++ Gadget Zero firmware
 *
 * Both share clk/rst_n. Each has its own SPI pins. The D+/D- bus is resolved
 * here from the two instances' uio_out/uio_oe:
 *   D+ = H drives ? H : D drives ? D : D's PULLUP pin driven 1 ? 1 : 0
 *   D- = H drives ? H : D drives ? D : 0                (host 15k pull-downs)
 * `contention` counts clocks on which both instances drive D+ or D-,
 * `conflict` those of them where the driven levels differ.
 * SPDX-License-Identifier: Apache-2.0
 */
`default_nettype none

module cosim_top (
    input  wire        clk,
    input  wire        rst_n,
    // instance H SPI (ui[0]=SCK ui[1]=COPI ui[2]=CS_N, uio_out[5]=CIPO)
    input  wire        h_sck,
    input  wire        h_copi,
    input  wire        h_cs_n,
    output wire        h_cipo,
    output wire        h_int,
    output wire [7:0]  h_uo,
    // instance D SPI
    input  wire        d_sck,
    input  wire        d_copi,
    input  wire        d_cs_n,
    output wire        d_cipo,
    output wire        d_int,
    output wire [7:0]  d_uo,
    // resolved bus and who drives it ([0]=D+ [1]=D-)
    output wire        bus_dp,
    output wire        bus_dm,
    output wire [1:0]  h_drive,
    output wire [1:0]  d_drive,
    output wire        d_pullup,
    output reg  [31:0] contention,
    output reg  [31:0] conflict
);

    wire [7:0] h_uio_out, h_uio_oe, d_uio_out, d_uio_oe;

    assign h_drive  = h_uio_oe[1:0];
    assign d_drive  = d_uio_oe[1:0];
    assign d_pullup = d_uio_oe[2] & d_uio_out[2];

    assign bus_dp = h_uio_oe[0] ? h_uio_out[0] :
                    d_uio_oe[0] ? d_uio_out[0] : d_pullup;
    assign bus_dm = h_uio_oe[1] ? h_uio_out[1] :
                    d_uio_oe[1] ? d_uio_out[1] : 1'b0;

    // uio_in: [0]=D+ [1]=D- [4]=SDA (released, pulled up), rest 0
    wire [7:0] uio_in = {3'b000, 1'b1, 2'b00, bus_dm, bus_dp};
    // ui_in: [0]=SCK [1]=COPI [2]=CS_N [3]=SCL=1 [5:4]=I2C addr 0 [6]=VBUS=1
    wire [7:0] h_ui = {1'b0, 1'b1, 2'b00, 1'b1, h_cs_n, h_copi, h_sck};
    wire [7:0] d_ui = {1'b0, 1'b1, 2'b00, 1'b1, d_cs_n, d_copi, d_sck};

    tt_um_rhgndf_usb_hcd u_h (
        .ui_in(h_ui), .uo_out(h_uo), .uio_in(uio_in),
        .uio_out(h_uio_out), .uio_oe(h_uio_oe),
        .ena(1'b1), .clk(clk), .rst_n(rst_n)
    );

    tt_um_rhgndf_usb_hcd u_d (
        .ui_in(d_ui), .uo_out(d_uo), .uio_in(uio_in),
        .uio_out(d_uio_out), .uio_oe(d_uio_oe),
        .ena(1'b1), .clk(clk), .rst_n(rst_n)
    );

    // packet-buffer refill timing (test/pkt_buf_check.v)
    pkt_buf_check u_h_buf_check (
        .clk(clk),
        .sie_take(u_h.u_sie.txv && u_h.u_sie.utmi_txready &&
                  u_h.u_sie.tx_is_data && u_h.u_sie.tx_rem > 8'd2),
        .sie_ok(u_h.u_regs.sie_ok),
        .spi_take(u_h.u_spi.cs_low && u_h.u_spi.sck_fall &&
                  u_h.u_spi.load_next && u_h.u_spi.addr == 4'hA),
        .host_ok(u_h.u_regs.host_ok)
    );

    pkt_buf_check u_d_buf_check (
        .clk(clk),
        .sie_take(u_d.u_sie.txv && u_d.u_sie.utmi_txready &&
                  u_d.u_sie.tx_is_data && u_d.u_sie.tx_rem > 8'd2),
        .sie_ok(u_d.u_regs.sie_ok),
        .spi_take(u_d.u_spi.cs_low && u_d.u_spi.sck_fall &&
                  u_d.u_spi.load_next && u_d.u_spi.addr == 4'hA),
        .host_ok(u_d.u_regs.host_ok)
    );

    assign h_cipo = h_uio_out[5];
    assign d_cipo = d_uio_out[5];
    assign h_int  = h_uo[0];
    assign d_int  = d_uo[0];

    wire both  = (h_uio_oe[0] & d_uio_oe[0]) | (h_uio_oe[1] & d_uio_oe[1]);
    wire fight = (h_uio_oe[0] & d_uio_oe[0] & (h_uio_out[0] ^ d_uio_out[0])) |
                 (h_uio_oe[1] & d_uio_oe[1] & (h_uio_out[1] ^ d_uio_out[1]));

    always @(posedge clk) begin
        if (!rst_n) begin
            contention <= 0;
            conflict   <= 0;
        end else begin
            if (both)  contention <= contention + 1;
            if (fight) conflict   <= conflict + 1;
        end
    end

    wire _unused = &{h_uio_oe[7:2], d_uio_oe[7:3], h_uio_out[7:6], h_uio_out[4:2],
                     d_uio_out[7:6], d_uio_out[4:3], 1'b0};

endmodule
