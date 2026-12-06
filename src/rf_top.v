// Register file, 32 words x 32 bits, one write port, two registered read
// ports with write-through. This is the behavioural model of tnt's rf_top
// register-file macro (sky130); on gf180mcu it is synthesized as flops.

`default_nettype none

module rf_top (
    input  wire [31:0] w_data,
    input  wire  [4:0] w_addr,
    input  wire        w_ena,
    input  wire  [4:0] ra_addr,
    input  wire  [4:0] rb_addr,
    output reg  [31:0] ra_data,
    output reg  [31:0] rb_data,
    input  wire        clk 
);

    reg [31:0] storage [0:31];


    always @(posedge clk)
    begin
        if (w_ena) 
            storage[w_addr] <= w_data;

        if (w_ena && (ra_addr == w_addr))
            ra_data <= w_data;
        else    
            ra_data <= storage[ra_addr];

        if (w_ena && (rb_addr == w_addr))
            rb_data <= w_data;
        else    
            rb_data <= storage[rb_addr];
    end 


endmodule /* rf_top */
